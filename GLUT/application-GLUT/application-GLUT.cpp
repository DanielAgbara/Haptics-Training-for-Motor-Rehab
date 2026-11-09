
//==============================================================================
// Two-device CHAI3D bilateral position-position teleoperation.
// Device 0: leader; Device 1: follower.
// Six keyboard-selectable visual reference paths (1-6).
// Press [t] to enable or disable the PD coupling.
//==============================================================================

#include "chai3d.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include "PathGenerators.h"
#include <vector>

#ifndef MACOSX
#include "GL/glut.h"
#else
#include "GLUT/glut.h"
#endif

using namespace chai3d;
using namespace std;

// Haptic devices and on-screen cursors.
const unsigned int MAX_DEVICES = 2;
unsigned int deviceCount = 0;
cHapticDeviceHandler* handler = nullptr;
cGenericHapticDevicePtr hapticDevices[MAX_DEVICES];
cShapeSphere* cursors[MAX_DEVICES] = { nullptr, nullptr };

// Six selectable, visual-only trajectories. All points are precomputed before
// the servo thread starts; switching paths never changes the PD force law.
const int PATH_COUNT = 6;
const int PATH_SAMPLES = 200;
const char* PATH_NAMES[PATH_COUNT] = {
    "Straight line", "Piecewise Bezier", "Natural cubic spline",
    "Clothoid-like (YZ)", "Screw-like line/arc (YZ)", "Minimum jerk (4 s)"
};
chai3d::cGenericObject* pathGroups[PATH_COUNT] = {};
int selectedPath = 0;

// Graphics objects.
cWorld* world = nullptr;
cCamera* camera = nullptr;
cDirectionalLight* light = nullptr;
cLabel* labelRates = nullptr;
cFrequencyCounter freqCounterGraphics;
cFrequencyCounter freqCounterHaptics;
cThread* hapticsThread = nullptr;
int windowW = 800;
int windowH = 500;

// These flags are accessed by both the graphics and haptics threads.
std::atomic<bool> useTeleop(false);
std::atomic<bool> simulationRunning(false);
std::atomic<bool> simulationFinished(true);

void resizeWindow(int w, int h);
void keySelect(unsigned char key, int x, int y);
void updateGraphics(void);
void graphicsTimer(int data);
void updateHaptics(void);
void close(void);

void createPathVisualizations()
{
    using namespace rehabpath;
    Path straight = line(cVector3d(0, -0.10, 0), cVector3d(0, 0.10, 0), PATH_SAMPLES);
    // Shared example waypoints (meters). X=0 keeps the paths in the visible YZ plane.
    Path waypoints = {
        cVector3d(0, -0.10, 0.00), cVector3d(0, -0.045, 0.045),
        cVector3d(0,  0.025,-0.040), cVector3d(0,  0.10, 0.00)
    };
    std::vector<Path> paths;
    paths.push_back(straight);
    paths.push_back(bezier(waypoints, PATH_SAMPLES, 0.0));
    paths.push_back(spline(waypoints, PATH_SAMPLES));
    paths.push_back(clothoid(waypoints, PATH_SAMPLES));
    paths.push_back(screw(waypoints, PATH_SAMPLES));
    paths.push_back(minimumJerk(waypoints, 4.0, PATH_SAMPLES).points);

    for (int k = 0; k < PATH_COUNT; ++k)
    {
        pathGroups[k] = new cGenericObject();
        world->addChild(pathGroups[k]);
        // Line segments are purely graphical, not part of haptic force calculations.
        for (size_t j = 1; j < paths[k].size(); ++j)
        {
            cShapeLine* segment = new cShapeLine(paths[k][j-1], paths[k][j]);
            segment->m_colorPointA.setGreenLime();
            segment->m_colorPointB.setGreenLime();
            segment->setLineWidth(5.0);
            pathGroups[k]->addChild(segment);
        }
        cShapeSphere* start = new cShapeSphere(0.006);
        start->setLocalPos(paths[k].front());
        start->m_material->setColorf(0.1f, 0.55f, 1.0f);
        pathGroups[k]->addChild(start);
        cShapeSphere* end = new cShapeSphere(0.006);
        end->setLocalPos(paths[k].back());
        end->m_material->setColorf(1.0f, 0.55f, 0.1f);
        pathGroups[k]->addChild(end);
        pathGroups[k]->setShowEnabled(k == selectedPath);
    }
}

int main(int argc, char* argv[])
{
    cout << "CHAI3D - Bilateral Teleoperation" << endl;
    cout << "[t] Enable / disable teleoperation" << endl;
    cout << "[1]-[6] Select reference path" << endl;
    cout << "[q] or [Esc] Quit" << endl;

    // Create the GLUT window.
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_RGB | GLUT_DEPTH | GLUT_DOUBLE);
    glutInitWindowSize(windowW, windowH);
    glutCreateWindow("CHAI3D - Bilateral Teleoperation");

#ifdef GLEW_VERSION
    glewInit();
#endif

    glutDisplayFunc(updateGraphics);
    glutKeyboardFunc(keySelect);
    glutReshapeFunc(resizeWindow);

    // Create the world, camera and light.
    world = new cWorld();
    world->m_backgroundColor.setBlack();

    createPathVisualizations();

    camera = new cCamera(world);
    world->addChild(camera);
    camera->set(cVector3d(0.5, 0.0, 0.0),
        cVector3d(0.0, 0.0, 0.0),
        cVector3d(0.0, 0.0, 1.0));
    camera->setClippingPlanes(0.01, 10.0);

    light = new cDirectionalLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setDir(-1.0, 0.0, 0.0);

    // Connect to two PHANToM Touch devices.
    handler = new cHapticDeviceHandler();
    deviceCount = std::min(handler->getNumDevices(), MAX_DEVICES);

    if (deviceCount != 2)
    {
        cerr << "Two haptic devices are required; found "
            << deviceCount << "." << endl;
        delete handler;
        handler = nullptr;
        delete world;
        world = nullptr;
        return 1;
    }

    for (unsigned int i = 0; i < deviceCount; ++i)
    {
        handler->getDevice(hapticDevices[i], i);

        if (!hapticDevices[i]->open())
        {
            cerr << "Could not open device " << i << "." << endl;
            for (unsigned int j = 0; j < i; ++j)
                hapticDevices[j]->close();

            delete handler;
            handler = nullptr;
            delete world;
            world = nullptr;
            return 1;
        }

        hapticDevices[i]->calibrate();

        // Create a cursor for each device.
        cursors[i] = new cShapeSphere(0.01);
        world->addChild(cursors[i]);

        if (i == 0)
            cursors[i]->m_material->setColorf(1.0f, 1.0f, 1.0f);
        else
            cursors[i]->m_material->setColorf(1.0f, 0.3f, 0.0f);

        if (hapticDevices[i]->getSpecifications().m_sensedRotation)
        {
            cursors[i]->setShowFrame(true);
            cursors[i]->setFrameSize(0.05);
        }
    }

    cFontPtr font = NEW_CFONT_CALIBRI_20();
    labelRates = new cLabel(font);
    labelRates->m_fontColor.setWhite();
    camera->m_frontLayer->addChild(labelRates);

    // Start the haptic servo thread and graphics timer.
    atexit(close);
    simulationFinished.store(false);
    simulationRunning.store(true);

    hapticsThread = new cThread();
    hapticsThread->start(updateHaptics, CTHREAD_PRIORITY_HAPTICS);

    glutTimerFunc(20, graphicsTimer, 0);
    glutMainLoop();
    return 0;
}

void resizeWindow(int w, int h)
{
    windowW = w;
    windowH = h;
}

void keySelect(unsigned char key, int x, int y)
{
    if (key == 'q' || key == 27)
    {
        exit(0);
    }

    if (key >= '1' && key <= '6')
    {
        selectedPath = key - '1';
        for (int i = 0; i < PATH_COUNT; ++i)
            pathGroups[i]->setShowEnabled(i == selectedPath);
        cout << "Reference path: " << PATH_NAMES[selectedPath] << endl;
    }

    if (key == 't')
    {
        const bool enabled = !useTeleop.load();
        useTeleop.store(enabled);
        cout << "Teleoperation: "
            << (enabled ? "ON" : "OFF") << endl;
    }
}

void graphicsTimer(int data)
{
    if (simulationRunning.load())
        glutPostRedisplay();

    glutTimerFunc(20, graphicsTimer, 0);
}

void updateGraphics(void)
{
    labelRates->setText(
        cStr(freqCounterGraphics.getFrequency(), 0) + " Hz / " +
        cStr(freqCounterHaptics.getFrequency(), 0) + " Hz");

    labelRates->setLocalPos(
        (int)(0.5 * (windowW - labelRates->getWidth())), 15);

    world->updateShadowMaps(false, false);
    camera->renderView(windowW, windowH);

    glutSwapBuffers();
    glFinish();

    freqCounterGraphics.signal(1);
}

void updateHaptics(void)
{
    // Position-position PD gains.
    const double KpLeader = 30.0;
    const double KdLeader = 0.5;
    const double KpFollower = 30.0;
    const double KdFollower = 0.5;

    const double maxOutputForce = 3.0;

    using Clock = std::chrono::steady_clock;

    auto previousTime = Clock::now();

    cVector3d previousPositions[MAX_DEVICES];
    bool firstSample = true;

    for (unsigned int i = 0; i < deviceCount; ++i)
        previousPositions[i].zero();

    while (simulationRunning.load())
    {
        cVector3d positions[MAX_DEVICES];
        cVector3d velocities[MAX_DEVICES];
        cVector3d forces[MAX_DEVICES];
        cMatrix3d rotations[MAX_DEVICES];

        // Read current device states.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            hapticDevices[i]->getPosition(positions[i]);
            hapticDevices[i]->getRotation(rotations[i]);

            velocities[i].zero();
            forces[i].zero();
        }

        // Estimate velocity from consecutive position samples.
        const auto currentTime = Clock::now();

        const double dt = std::chrono::duration<double>(
            currentTime - previousTime).count();

        if (!firstSample && dt > 1e-6)
        {
            for (unsigned int i = 0; i < deviceCount; ++i)
            {
                velocities[i] =
                    (positions[i] - previousPositions[i]) / dt;
            }
        }

        // Update cursor positions and orientations.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            cursors[i]->setLocalPos(positions[i]);
            cursors[i]->setLocalRot(rotations[i]);

            previousPositions[i] = positions[i];
        }

        // Bilateral spring-damper coupling.
        if (useTeleop.load() && !firstSample && dt > 1e-6)
        {
            const cVector3d positionError =
                positions[0] - positions[1];

            const cVector3d velocityError =
                velocities[0] - velocities[1];

            // Leader receives opposing restoring force.
            forces[0] =
                -KpLeader * positionError
                - KdLeader * velocityError;

            // Follower receives the corresponding coupling force.
            forces[1] =
                KpFollower * positionError
                + KdFollower * velocityError;
        }

        // Limit commanded forces and send them to the devices.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            const double magnitude = forces[i].length();

            if (magnitude > maxOutputForce)
                forces[i].mul(maxOutputForce / magnitude);

            hapticDevices[i]->setForceAndTorqueAndGripperForce(
                forces[i],
                cVector3d(0.0, 0.0, 0.0),
                0.0);
        }

        previousTime = currentTime;
        firstSample = false;

        freqCounterHaptics.signal(1);
    }

    // Clear commanded forces when the haptic thread ends.
    for (unsigned int i = 0; i < deviceCount; ++i)
    {
        hapticDevices[i]->setForceAndTorqueAndGripperForce(
            cVector3d(0.0, 0.0, 0.0),
            cVector3d(0.0, 0.0, 0.0),
            0.0);
    }

    simulationFinished.store(true);
}

void close(void)
{
    simulationRunning.store(false);

    while (!simulationFinished.load())
        cSleepMs(10);

    for (unsigned int i = 0; i < deviceCount; ++i)
    {
        if (hapticDevices[i])
            hapticDevices[i]->close();
    }

    delete hapticsThread;
    delete world;
    delete handler;
}

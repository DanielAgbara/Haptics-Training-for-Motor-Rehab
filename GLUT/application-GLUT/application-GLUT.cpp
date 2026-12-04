// ==============================================================================
// Dual-PHANToM haptic controller testing application.
// Device 0: unaffected hand; Device 1: assisted hand.
// No haptics, unilateral assistance, bilateral asymmetric assistance.
// Supervised bench test only: PHANToM position status is unreliable on this installation.
// Do not use for human-subject experiments until driver status is resolved.
// ==============================================================================

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "chai3d.h"
#include <limits>
#include <cmath>
#include <string>
#include <algorithm>
#include <atomic>
#include <chrono>
#include "RehabilitationController.h"
#include "TrajectoryManager.h"
#include "WorkspaceMapping.h"
#include "ExperimentConfig.h"
#include "ExperimentManager.h"
#include "DataLogger.h"
#include <memory>
#include <fstream>
#include <iomanip>
#include <vector>
#include <mutex>
#include <cstdlib>
#include <iostream>
#include <cerrno>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

#ifndef MACOSX
#include "GL/glut.h"
#else
#include "GLUT/glut.h"
#endif

using namespace chai3d;
using namespace std;

// ==============================================================================
// 1. TEST CONFIGURATION (SI units)
// ==============================================================================
constexpr unsigned int MAX_DEVICES = 2;
constexpr double MAX_FORCE_N = 3.0;       // Requested ceiling, not a continuous rating.
constexpr double MIN_DT_S = 1e-6;
constexpr double MAX_DT_S = 0.05;
constexpr int GRAPHICS_INTERVAL_MS = 20;
// Display settings only: no changes to physical path dimensions or tolerances.
constexpr double CURSOR_RADIUS_M = 0.004;
constexpr double CAMERA_DISTANCE_M = 0.30;
constexpr double PATH_LIFT_M = 0.025;
constexpr double START_GUIDE_CAP_N = 0.6;
constexpr int LEADER_GREY_SWITCH = 0;
// Development-only guard against applying force near the stylus holders.
// This is NOT a hardware dock detector. Verify clearance on the real devices.
constexpr double MIN_DOCK_CLEARANCE_M = 0.015;

// ==============================================================================
// 2. DEVICES, GRAPHICS AND SHARED STATE
// ==============================================================================
// Device 0 = unaffected hand (white); device 1 = affected hand (orange).
unsigned int deviceCount = 0;
cHapticDeviceHandler* handler = nullptr;
cGenericHapticDevicePtr hapticDevices[MAX_DEVICES];
cShapeSphere* cursors[MAX_DEVICES] = { nullptr, nullptr };

// Workspace mapping is initialized once, before any graphics or servo threads.
rehabworkspace::CalibrationResult workspace;
std::atomic<bool> awayFromHolders(false);
std::atomic<bool> trialRunning(false);
std::atomic<const rehabpath::Trajectory*> previewStart(nullptr);

// Trajectory rendering and preview state are owned by the graphics thread.
rehabtrajectory::TrajectoryManager trajectoryManager;
cLabel* labelPath = nullptr;
cLabel* labelTrial = nullptr;
cLabel* transitionTitle = nullptr;
cLabel* transitionStage = nullptr;
cLabel* transitionPrompt = nullptr;

// Protocol mode is separate from the graphics-rate manual preview.
namespace ex = rehabexperiment;
ex::ExperimentConfig studyConfig;
std::unique_ptr<ex::ExperimentManager> experiment;
std::unique_ptr<ex::DataLogger> logger;
std::mutex experimentMutex; // Servo uses try_lock; never waits for disk I/O.
std::vector<ex::Sample> trialSamples;
constexpr std::size_t SAMPLE_CAPACITY = 300000;
std::atomic<ex::State> protocolState(ex::State::WaitingForStart);
std::atomic<bool> goRequested(false), abortRequested(false), skipRequested(false);
bool testing = false;
bool skipPending = false; // Graphics thread only.
std::atomic<bool> loggingFailed(false);
unsigned participantSlot = 0, leaderDevice = 0;
std::string sessionFolder;
std::string trialTitle; // Graphics-thread only.
bool quitAfterSave = false;
bool savedForQuit = false;
// Immutable while a trial is active. Only changed after the terminal state.
const rehabpath::Trajectory* protocolPath = nullptr;

// Graphics objects.
cWorld* world = nullptr;
cCamera* camera = nullptr;
cDirectionalLight* light = nullptr;
cLabel* labelRates = nullptr;
cLabel* labelMode = nullptr;
cLabel* labelKeys = nullptr;
cLabel* labelDevices = nullptr;
cLabel* labelLimits = nullptr;
double maxForce[MAX_DEVICES] = {}; // Effective device-specific limits; set before servo starts.
std::mutex poseMutex;
std::atomic<bool> positionOK[MAX_DEVICES];
std::atomic<bool> rawPositionStatus[MAX_DEVICES];
std::atomic<bool> forceFault(false);
cVector3d displayedPositions[MAX_DEVICES];
cFrequencyCounter freqCounterGraphics;
cFrequencyCounter freqCounterHaptics;
cThread* hapticsThread = nullptr;
int windowW = 1100;
int windowH = 800;

// These flags are accessed by both the graphics and haptics threads.
std::atomic<int> feedbackMode(rehabcontrol::NO_HAPTICS);
std::atomic<bool> simulationRunning(false);
std::atomic<bool> simulationFinished(true);

// =============================================================================
// 3. FUNCTION DECLARATIONS AND HELPERS
// =============================================================================
void resizeWindow(int w, int h);
void keySelect(unsigned char key, int x, int y);
void updateGraphics(void);
void graphicsTimer(int data);
void updateHaptics(void);
void close(void);

const char* modeName(int mode)
{
    switch (mode) {
        case rehabcontrol::UNILATERAL: return "UNILATERAL ASSISTANCE";
        case rehabcontrol::BILATERAL: return "BILATERAL ASSISTANCE";
        default: return "NO HAPTICS";
    }
}

// Send zero torque and gripper force: this experiment uses translation only.
bool commandForce(unsigned int i, const cVector3d& force)
{
    return hapticDevices[i]->setForceAndTorqueAndGripperForce(
        force, cVector3d(0, 0, 0), 0.0);
}

// Request immediate zero force on both devices (including on a fault).
void zeroAllForces()
{
    for (unsigned int i = 0; i < deviceCount; ++i)
        commandForce(i, cVector3d(0, 0, 0));
}

// Disarm before resetting or changing the selected trajectory.
void disarmTrial()
{
    previewStart.store(nullptr);
    goRequested.store(false);
    trialRunning.store(false);
    feedbackMode.store(rehabcontrol::NO_HAPTICS);
}

// Select the scheduled geometry on the graphics thread, then prepare the
// experiment manager. The servo cannot observe a partly prepared trial.
void selectStudyPath(const std::string& id)
{
    for (std::size_t i = 0; i < trajectoryManager.count(); ++i)
    {
        trajectoryManager.select(i);
        if (trajectoryManager.current().id == id) return;
    }
    throw std::runtime_error("Unknown trajectory ID: " + id);
}

// Human-readable stage names for both experiment modes.
const char* stageName(ex::Phase phase)
{
    switch (phase) {
        case ex::Phase::Practice: return "Practice";
        case ex::Phase::PreTest: return "Pre-test";
        case ex::Phase::Familiarization: return "Familiarization";
        case ex::Phase::ConditionTrial: return "Scored trials";
        default: return "Post-test";
    }
}

void prepareStudyTrial()
{
    const auto& trial = experiment->current();
    trialTitle = "Trial " + std::to_string(trial.number) + "/" + std::to_string(experiment->schedule().size()) + " | " + ex::name(trial.phase);
    selectStudyPath(trial.shape);
    protocolPath = &trajectoryManager.current();
    trialSamples.clear();
    goRequested.store(false);
    abortRequested.store(false);
    experiment->prepare(*protocolPath);
    protocolState.store(experiment->state());
}

int controllerMode(ex::Condition c)
{
    if (c == ex::Condition::U) return rehabcontrol::UNILATERAL;
    if (c == ex::Condition::B) return rehabcontrol::BILATERAL;
    return rehabcontrol::NO_HAPTICS;
}

// Called only after terminal state publication. No file writes on servo.
void saveAndAdvanceStudy()
{
    std::lock_guard<std::mutex> lock(experimentMutex);
    const auto state = experiment->state();
    try {
        ex::TrialMetrics metrics;
        if (state == ex::State::Completed)
            metrics = ex::evaluate(*protocolPath, experiment->events(), trialSamples, studyConfig);
        else metrics.reason = experiment->reason();
        logger->saveAttempt(experiment->current(), 1, experiment->events(),
                            trialSamples, state, experiment->reason(), metrics);
        if (quitAfterSave) {
            // Exit outside the mutex; shutdown waits for the servo.
            savedForQuit = true;
            loggingFailed.store(true); // Inhibit any further trial activity.
            return;
        }
        experiment->advance();
        skipPending = false;
        skipRequested.store(false);
        protocolPath = nullptr;
        if (experiment->state() == ex::State::WaitingForStart) prepareStudyTrial();
        else {
            if (experiment->state() == ex::State::Rest) {
                const auto& next = experiment->current();
                selectStudyPath(next.shape);
                trialTitle = next.block ? "Next: training block " + std::to_string(next.block) :
                    next.phase == ex::Phase::PreTest ? "Next: pre-test" : "Next: post-test";
            }
            protocolState.store(experiment->state());
        }
    } catch (const std::exception& e) {
        loggingFailed.store(true);
        cerr << "Study stopped: " << e.what() << endl;
    }
}

// ==============================================================================
// 4. INITIALIZATION
// ==============================================================================
bool createSessionDirectory(const std::string& path)
{
#ifdef _WIN32
    const int result = _mkdir(path.c_str());
#else
    const int result = mkdir(path.c_str(), 0777);
#endif
    if (result == 0) return true;
    if (errno == EEXIST) return false;
    throw std::runtime_error("Cannot create session directory: " + path);
}

int main(int argc, char* argv[])
{
    // Bench sessions use the same protocol and logging with fewer repetitions.
    // Both session modes take a recruitment slot and a physical leader index.
    if (argc > 1) {
        try {
            testing = std::string(argv[1]) == "--test-experiment";
            if ((argc != 4 && argc != 5) || (!testing && std::string(argv[1]) != "--experiment"))
                throw std::invalid_argument("Usage: app [--test-experiment|--experiment] SLOT LEADER [SESSION_FOLDER]");
            participantSlot = static_cast<unsigned>(std::stoul(argv[2]));
            leaderDevice = static_cast<unsigned>(std::stoul(argv[3]));
            if (participantSlot >= 12 || leaderDevice > 1) throw std::invalid_argument("Invalid slot or leader");
            if (testing) studyConfig.repetitionsPerShape = 1;
            if (argc == 5) {
                sessionFolder = argv[4];
            } else {
                const std::string parent = testing ? "Test-data" : "data";
                createSessionDirectory(parent);
                for (unsigned index = 1; ; ++index) {
                    const std::string number = std::to_string(index);
                    sessionFolder = parent + (testing ? "/test_" : index < 10 ? "/subject_0" : "/subject_") + number;
                    if (createSessionDirectory(sessionFolder)) break;
                }
            }
            cout << "Session output: " << sessionFolder << endl;
            experiment.reset(new ex::ExperimentManager(studyConfig, participantSlot));
            logger.reset(new ex::DataLogger(sessionFolder));
            trialSamples.reserve(SAMPLE_CAPACITY);
            argc = 1; // Do not pass protocol arguments to GLUT.
            argv[1] = nullptr;
        } catch (const std::exception& e) { cerr << e.what() << endl; return 1; }
    }
    cout << "CHAI3D - Haptic Controller Test" << endl;
    cout << "[0/N] No haptics" << endl;
    cout << "[1/U] Unilateral assistance" << endl;
    cout << "[2/B] Bilateral assistance" << endl;
    cout << "[P] Next path   [O] Previous path   [R] Repeat path" << endl;
    cout << "[Q/Esc] Quit" << endl;
    cout << "Requested force cap: " << MAX_FORCE_N << " N" << endl;
    cout << "Starts with zero commanded force. Verify common device coordinates." << endl;

    cout << "BENCH TEST ONLY: unverified position status permits visualization only." << endl;

    // Connect to two PHANToM Touch devices.
    handler = new cHapticDeviceHandler();
    deviceCount = (std::min)(handler->getNumDevices(), MAX_DEVICES);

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

        if (!hapticDevices[i] || !hapticDevices[i]->open())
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

        // Never exceed the device-reported maximum, even if the requested cap is higher.
        const double rated = hapticDevices[i]->getSpecifications().m_maxLinearForce;
        maxForce[i] = std::isfinite(rated) && rated > 0.0
            ? (std::min)(MAX_FORCE_N, rated) : 0.0;
        cout << "Device " << i << " effective force cap: " << maxForce[i] << " N" << endl;

        if (!commandForce(i, cVector3d(0, 0, 0)))
            forceFault.store(true);
        displayedPositions[i].zero();
        positionOK[i].store(false);
        rawPositionStatus[i].store(false);

    }

    // Both styluses must already be seated in their holders at program launch.
    // The calibration helper requests zero forces, calls the CHAI3D calibration
    // hook, and averages 200 stationary samples before the window is created.
    // Arrays are kept in leader/follower order for the controller and logger.
    if (experiment && leaderDevice == 1) {
        std::swap(hapticDevices[0], hapticDevices[1]);
        std::swap(maxForce[0], maxForce[1]);
    }
    rehabworkspace::CalibrationConfig calibration;
    // Temporary visualization-only fallback for the known PHANToM status issue.
    calibration.allowUnverifiedPositionForPreview = !experiment;
    // Adjust taskOffset separately for each device after measuring usable workspace.
    // calibration.device[0].taskOffset = cVector3d(0, y0, z0);
    // calibration.device[1].taskOffset = cVector3d(0, y1, z1);
    cout << "Keep both styluses in their holders: calibrating..." << endl;
    workspace = rehabworkspace::calibrateInkwells(hapticDevices, calibration);
    cout << workspace.message << endl;
    if (!workspace.success || forceFault.load() || (experiment && !workspace.assistanceEligible()))
    {
        zeroAllForces();
        for (unsigned int i = 0; i < deviceCount; ++i) hapticDevices[i]->close();
        delete handler;
        return 1;
    }
    for (unsigned int i = 0; i < deviceCount; ++i)
    {
        displayedPositions[i] = workspace.mapping[i].mapPosition(
            workspace.mapping[i].inkwellOrigin());
        cout << "D" << i << " inkwell origin: " <<
            workspace.mapping[i].inkwellOrigin().str(4) << " m" << endl;
    }
    cout << "Calibration complete. Remove styluses after window appears." << endl;

    // Create the GLUT window.
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_RGB | GLUT_DEPTH | GLUT_DOUBLE);
    glutInitWindowSize(windowW, windowH);
    glutCreateWindow("CHAI3D - Haptic Controller Test");

#ifdef GLEW_VERSION
    glewInit();
#endif

    glutDisplayFunc(updateGraphics);
    glutKeyboardFunc(keySelect);
    glutIgnoreKeyRepeat(1);
    glutReshapeFunc(resizeWindow);

    // Create the world, camera and light.
    world = new cWorld();
    world->m_backgroundColor.setBlack();

    camera = new cCamera(world);
    world->addChild(camera);
    camera->set(cVector3d(CAMERA_DISTANCE_M, 0.0, PATH_LIFT_M),
        cVector3d(0.0, 0.0, PATH_LIFT_M),
        cVector3d(0.0, 0.0, 1.0));
    camera->setClippingPlanes(0.01, 10.0);

    light = new cDirectionalLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setDir(-1.0, 0.0, 0.0);

    // Only create visible cursors after successful workspace calibration.
    for (unsigned int i = 0; i < deviceCount; ++i)
    {
        cursors[i] = new cShapeSphere(CURSOR_RADIUS_M);
        world->addChild(cursors[i]);
        cursors[i]->setLocalPos(displayedPositions[i]);
        if (i == 0) cursors[i]->m_material->setColorf(1.0f, 1.0f, 1.0f);
        else cursors[i]->m_material->setColorf(1.0f, 0.3f, 0.0f);
    }
    try
    {
        rehabpath::LibraryConfig paths;
        paths.verticalOffset = PATH_LIFT_M;
        trajectoryManager.initialize(world, paths);
        if (experiment) {
            logger->saveSchedule(studyConfig, experiment->schedule(), participantSlot, leaderDevice);
            for (const auto& id : studyConfig.shapes) {
                selectStudyPath(id);
                logger->savePath(trajectoryManager.current());
            }
            const std::string metadata = sessionFolder + "/workspace.csv";
            if (std::ifstream(metadata).good()) throw std::runtime_error("Workspace file already exists");
            std::ofstream f(metadata);
            f.exceptions(std::ios::failbit | std::ios::badbit);
            f << std::setprecision(17) << "role,physical_index,origin_x,origin_y,origin_z,y_axis_x,y_axis_y,y_axis_z,z_axis_x,z_axis_y,z_axis_z,offset_x,offset_y,offset_z,force_cap_n\n";
            for (unsigned i=0;i<2;++i) {
                const auto& o=workspace.mapping[i].inkwellOrigin();
                const auto& d=calibration.device[i];
                f << (i==0?"L":"F") << ',' << (i==0?leaderDevice:1-leaderDevice)
                  << ',' << o.x() << ',' << o.y() << ',' << o.z()
                  << ',' << d.yAxis.x() << ',' << d.yAxis.y() << ',' << d.yAxis.z()
                  << ',' << d.zAxis.x() << ',' << d.zAxis.y() << ',' << d.zAxis.z()
                  << ',' << d.taskOffset.x() << ',' << d.taskOffset.y() << ',' << d.taskOffset.z()
                  << ',' << maxForce[i] << '\n';
            }
            f.close();
            // Start on the practice transition, not on a live trajectory.
            protocolState.store(experiment->state());
        }
    }
    catch (const std::exception& e)
    {
        cerr << "Trajectory initialization failed: " << e.what() << endl;
        zeroAllForces();
        for (unsigned int i = 0; i < deviceCount; ++i) hapticDevices[i]->close();
        delete world;
        delete handler;
        return 1;
    }

    // All overlays are owned and updated by the graphics thread.
    cFontPtr font = NEW_CFONT_CALIBRI_20();
    cLabel** labels[] = { &labelRates, &labelMode, &labelKeys,
                          &labelDevices, &labelLimits, &labelPath, &labelTrial };
    for (auto label : labels)
    {
        *label = new cLabel(font);
        (*label)->m_fontColor.setWhite();
        camera->m_frontLayer->addChild(*label);
    }
    // Dedicated centered transition labels (graphics thread only).
    transitionTitle = new cLabel(NEW_CFONT_CALIBRI_20());
    transitionStage = new cLabel(font);
    transitionPrompt = new cLabel(font);
    for (auto* label : {transitionTitle, transitionStage, transitionPrompt}) {
        label->m_fontColor.setWhite();
        camera->m_frontLayer->addChild(label);
        label->setShowEnabled(false);
    }
    if (experiment) labelKeys->setText(std::string("Leader grey button: GO   Space: continue   X: Abort   Q: Quit") +
        (testing ? "   S: Skip trial" : ""));
    else labelKeys->setText("0/N: None  1/U: Unilateral  2/B: Bilateral  P/O: Path  R: Repeat  Q: Quit");
    labelLimits->setText("Caps D0/D1: " + cStr(maxForce[0], 1) + "/" +
        cStr(maxForce[1], 1) + " N");

    // Start the haptic servo thread and graphics timer.
    atexit(close);
    simulationFinished.store(false);
    simulationRunning.store(true);

    hapticsThread = new cThread();
    hapticsThread->start(updateHaptics, CTHREAD_PRIORITY_HAPTICS);

    glutTimerFunc(GRAPHICS_INTERVAL_MS, graphicsTimer, 0);
    glutMainLoop();
    return 0;
}

// ==============================================================================
// 5. KEYBOARD AND GRAPHICS CALLBACKS
// ==============================================================================
void resizeWindow(int w, int h)
{
    windowW = w;
    windowH = h;
}

void keySelect(unsigned char key, int x, int y)
{
    if (key == 'q' || key == 'Q' || key == 27) {
        if (experiment && !loggingFailed.load()) {
            const auto state = protocolState.load();
            if (state == ex::State::Running || state == ex::State::Ready || state == ex::State::WaitingForStart) {
                quitAfterSave = true;
                abortRequested.store(true);
                cout << "Abort requested. Saving attempt before quitting." << endl;
                return;
            }
            if (state == ex::State::Completed || state == ex::State::Aborted) {
                quitAfterSave = true;
                cout << "Saving current attempt before quitting." << endl; return;
            }
        }
        exit(0);
    }

    if (experiment) {
        if (loggingFailed.load()) return;
        const auto state = protocolState.load();
        if ((key == 's' || key == 'S') && testing && !skipPending &&
            (state == ex::State::WaitingForStart || state == ex::State::Ready || state == ex::State::Running)) {
            skipPending = true;
            skipRequested.store(true);
        }
        if ((key == 'x' || key == 'X') &&
            (state == ex::State::Running || state == ex::State::Ready || state == ex::State::WaitingForStart))
            abortRequested.store(true);
        if (key == ' ') {
            if (state == ex::State::Aborted) {
                saveAndAdvanceStudy();
                if (savedForQuit) exit(0);
            }
            else if (state == ex::State::Rest) {
                std::lock_guard<std::mutex> lock(experimentMutex);
                experiment->endRest(); prepareStudyTrial();
            }
        }
        return; // No manual controller/path changes in protocol mode.
    }
    if (key == 'p' || key == 'P') { disarmTrial(); trajectoryManager.next(); return; }
    if (key == 'o' || key == 'O') { disarmTrial(); trajectoryManager.previous(); return; }
    if (key == 'r' || key == 'R') { disarmTrial(); trajectoryManager.reset(); return; }

    int mode;
    switch (key) {
        case '0': case 'n': case 'N': mode = rehabcontrol::NO_HAPTICS; break;
        case '1': case 'u': case 'U': mode = rehabcontrol::UNILATERAL; break;
        case '2': case 'b': case 'B': mode = rehabcontrol::BILATERAL; break;
        default: return;
    }
    if (mode != rehabcontrol::NO_HAPTICS &&
        (!workspace.assistanceEligible() || !rawPositionStatus[0].load() ||
         !rawPositionStatus[1].load() || !awayFromHolders.load() ||
         !positionOK[0].load() || !positionOK[1].load() || forceFault.load() ||
         maxForce[0] <= 0.0 || maxForce[1] <= 0.0)) {
        cout << "Assistance blocked: check device status." << endl;
        return;
    }
    feedbackMode.store(mode);
    cout << "Feedback mode: " << modeName(mode) << endl;
}

void graphicsTimer(int data)
{
    if (simulationRunning.load())
        glutPostRedisplay();

    glutTimerFunc(GRAPHICS_INTERVAL_MS, graphicsTimer, 0);
}

void updateGraphics(void)
{
    if (experiment && !loggingFailed.load()) {
        const auto state = protocolState.load();
        if (state == ex::State::Completed || ((quitAfterSave || skipPending) && state == ex::State::Aborted)) {
            saveAndAdvanceStudy();
            if (savedForQuit) exit(0);
        }
    }
    // Only the graphics thread modifies scene objects.
    cVector3d snapshot[MAX_DEVICES];
    {
        std::lock_guard<std::mutex> lock(poseMutex);
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            snapshot[i] = displayedPositions[i];
            cursors[i]->setLocalPos(snapshot[i]);
        }
    }
    // Update preview using mapped positions. Only the application controls forces.
    const bool valid = positionOK[0].load() && positionOK[1].load() &&
                       awayFromHolders.load() && !forceFault.load();
    if (!experiment) {
        const bool wasRunning = trajectoryManager.running();
        trajectoryManager.update(snapshot[0], snapshot[1], valid, goRequested.exchange(false));
        previewStart.store(trajectoryManager.state() == rehabtrajectory::TrajectoryManager::TrialState::WAIT_FOR_START
            ? &trajectoryManager.current() : nullptr);
        if (wasRunning && !trajectoryManager.running()) disarmTrial();
        else trialRunning.store(trajectoryManager.running());
        labelTrial->setText(trajectoryManager.trialText());
    } else {
        const auto state = protocolState.load();
        const char* message = state == ex::State::Ready ? "Ready - press the leader grey button" :
            state == ex::State::Running ? "GO - follow arrows" :
            state == ex::State::Completed ? "Complete - saving" :
            state == ex::State::Aborted ? "Aborted - SPACE to save and advance" :
            state == ex::State::Rest ? "SPACE to continue" :
            state == ex::State::SessionComplete ? "Session complete" : "Move both cursors to start";
        labelTrial->setText(loggingFailed.load() ? "LOGGING ERROR - session stopped" : trialTitle + " | " + message);
    }
    labelMode->setText(experiment ? std::string(testing ? "TEST EXPERIMENT: " : "EXPERIMENT: ") + modeName(feedbackMode.load()) : std::string(workspace.assistanceEligible() ? "BENCH: " : "PREVIEW ONLY: ") + modeName(feedbackMode.load()));
    labelPath->setText(trajectoryManager.pathText());
    labelPath->setLocalPos(15, windowH - 150);
    labelTrial->setLocalPos(15, windowH - 180);
    labelMode->setLocalPos(15, windowH - 30);
    labelKeys->setLocalPos(15, windowH - 60);
    labelDevices->setText(std::string("White D0: ") + (positionOK[0].load() ? "FINITE" : "INVALID") +
        "   Orange D1: " + (positionOK[1].load() ? "FINITE" : "INVALID") +
        (forceFault.load() ? "   FORCE ERROR" : ""));
    labelDevices->setLocalPos(15, windowH - 90);
    labelLimits->setLocalPos(15, windowH - 120);

    labelRates->setText(
        cStr(freqCounterGraphics.getFrequency(), 0) + " Hz / " +
        cStr(freqCounterHaptics.getFrequency(), 0) + " Hz");

    labelRates->setLocalPos(
        (int)(0.5 * (windowW - labelRates->getWidth())), 15);

    // Rest is a real protocol state: no path, cursors, or trial overlays.
    const bool transition = experiment && !loggingFailed.load() &&
        protocolState.load() == ex::State::Rest;
    trajectoryManager.setVisible(!transition);
    for (unsigned i = 0; i < deviceCount; ++i) cursors[i]->setShowEnabled(!transition);
    for (auto* label : {labelRates, labelMode, labelKeys, labelDevices,
                        labelLimits, labelPath, labelTrial}) label->setShowEnabled(!transition);
    for (auto* label : {transitionTitle, transitionStage, transitionPrompt})
        label->setShowEnabled(transition);
    if (transition) {
        // The schedule cursor changes only on the graphics thread.
        const auto& next = experiment->current();
        transitionTitle->setText(next.block ? "BLOCK " + std::to_string(next.block) + " OF 3" :
            std::string(stageName(next.phase)));
        transitionStage->setText(next.block ? std::string(stageName(next.phase)) + " | " +
            modeName(controllerMode(next.condition)) : (testing ? "TEST EXPERIMENT" : "EXPERIMENT"));
        transitionPrompt->setText("Press SPACEBAR to continue");
        auto center = [&](cLabel* label, int offset) {
            label->setLocalPos((windowW - label->getWidth()) / 2.0, windowH / 2.0 + offset);
        };
        center(transitionTitle, 55);
        center(transitionStage, 15);
        center(transitionPrompt, -45);
    }

    world->updateShadowMaps(false, false);
    camera->renderView(windowW, windowH);

    glutSwapBuffers();
    glFinish();

    freqCounterGraphics.signal(1);
}

// ==============================================================================
// 6. HAPTIC SERVO LOOP
// ==============================================================================
void updateHaptics(void)
{
    using Clock = std::chrono::steady_clock;
    rehabcontrol::Gains gains;
    if (experiment) {
        gains.affectedK = studyConfig.stiffness;
        gains.affectedB = studyConfig.followerDamping;
        gains.unaffectedB = studyConfig.leaderDamping;
    } // Control equations and gains live in the header.
    const cVector3d zero(0, 0, 0);
    cVector3d previousPositions[MAX_DEVICES] = { zero, zero };
    cVector3d lastCommandedForces[MAX_DEVICES] = { zero, zero };
    auto previousTime = Clock::now();
    const auto sessionStart = previousTime;
    auto lastDiagnostic = previousTime;
    bool previousSampleValid = false;
    bool buttonReleased = false;

    while (simulationRunning.load())
    {
        cVector3d positions[MAX_DEVICES];
        cVector3d velocities[MAX_DEVICES] = { zero, zero };
        cVector3d forces[MAX_DEVICES] = { zero, zero };
        bool allPositionsValid = true;
        bool allStatusVerified = true;
        bool clearOfHolders = true;
        bool finiteSample[MAX_DEVICES] = {};

        // STEP 1: Read both devices before computing inter-hand coupling.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            positions[i] = cVector3d(nan, nan, nan);
            const bool status = hapticDevices[i]->getPosition(positions[i]);
            finiteSample[i] = std::isfinite(positions[i].length());

            // Finite data permits visual preview only. Force commands also
            // require verified calibration and successful current read status.
            rawPositionStatus[i].store(status);
            allStatusVerified = allStatusVerified && status;
            clearOfHolders = clearOfHolders && finiteSample[i] &&
                (positions[i] - workspace.mapping[i].inkwellOrigin()).length() > MIN_DOCK_CLEARANCE_M;
            positionOK[i].store(finiteSample[i]);
            allPositionsValid = allPositionsValid && finiteSample[i];
        }

        awayFromHolders.store(clearOfHolders);

        // STEP 2: Estimate raw velocities using consecutive valid samples.
        const auto now = Clock::now();
        const double dt = std::chrono::duration<double>(now - previousTime).count();
        bool validVelocity = allPositionsValid && previousSampleValid &&
                             dt > MIN_DT_S && dt < MAX_DT_S;
        if (validVelocity)
        {
            for (unsigned int i = 0; i < deviceCount; ++i)
            {
                velocities[i] = (positions[i] - previousPositions[i]) / dt;
                validVelocity = validVelocity && std::isfinite(velocities[i].length());
            }
        }

        // STEP 3: Map positions and velocities into the shared YZ task plane.
        cVector3d taskPositions[MAX_DEVICES] = {zero, zero};
        cVector3d taskVelocities[MAX_DEVICES] = {zero, zero};
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            if (finiteSample[i]) taskPositions[i] = workspace.mapping[i].mapPosition(positions[i]);
            if (validVelocity) taskVelocities[i] = workspace.mapping[i].mapVelocity(velocities[i]);
        }
        // Share mapped positions with graphics without waiting on its mutex.
        if (poseMutex.try_lock())
        {
            for (unsigned int i = 0; i < deviceCount; ++i)
                if (finiteSample[i]) displayedPositions[i] = taskPositions[i];
            poseMutex.unlock();
        }

        // STEP 4: Compute the selected control law once per servo iteration.
        // Invalid samples or a timing gap disarm assistance; reselect manually.
        const bool canAssist = workspace.assistanceEligible() && allStatusVerified &&
            clearOfHolders && validVelocity && !forceFault.load();
        if (!canAssist)
            feedbackMode.store(rehabcontrol::NO_HAPTICS);

        // Device arrays are reordered at startup, so index zero is the leader.
        bool down = false;
        const bool read = hapticDevices[0]->getUserSwitch(LEADER_GREY_SWITCH, down);
        const bool pressed = read && down && buttonReleased;
        buttonReleased = read && !down;
        const auto* start = previewStart.load();
        if (pressed && canAssist && start && start->start.contains(taskPositions[0]) &&
            start->start.contains(taskPositions[1])) goRequested.store(true);

        // Protocol timing is driven by synchronized servo samples, not graphics.
        ex::Sample sample;
        std::unique_lock<std::mutex> studyLock(experimentMutex, std::defer_lock);
        bool recordSample = false;
        if (experiment) {
            trialRunning.store(false);
            feedbackMode.store(rehabcontrol::NO_HAPTICS);
            if (studyLock.try_lock() && !loggingFailed.load()) {
                sample.time = std::chrono::duration<double>(now-sessionStart).count();
                sample.valid = canAssist && maxForce[0]>0 && maxForce[1]>0;
                for (unsigned i=0;i<2;++i) {
                    sample.position[i]=taskPositions[i]; sample.velocity[i]=taskVelocities[i];
                    sample.rawPosition[i]=positions[i];
                }
                const auto before = experiment->state();
                // While waiting, invalid startup/dock samples do not constitute a trial.
                if (skipRequested.exchange(false)) experiment->abort("operator_skip");
                if (abortRequested.exchange(false)) experiment->abort();
                if (before == ex::State::Running || sample.valid) experiment->update(sample);
                // A latched force fault must not leave the protocol waiting indefinitely.
                if (forceFault.load()) experiment->abort("force_command_fault");
                if (pressed && sample.valid) experiment->go(sample.time);
                auto state = experiment->state();
                recordSample = before == ex::State::Running || state == ex::State::Running;
                if (recordSample && trialSamples.size() >= SAMPLE_CAPACITY) {
                    experiment->abort("buffer_overflow"); recordSample=false;
                    state=experiment->state();
                }
                if (sample.valid && (state == ex::State::WaitingForStart || state == ex::State::Ready) &&
                    experiment->current().number > 1)
                    start = protocolPath;
                if (state == ex::State::Running) {
                    trialRunning.store(true);
                    feedbackMode.store(controllerMode(experiment->requestedCondition()));
                }
            }
        }
        const int mode = feedbackMode.load();
        const bool guiding = canAssist && start && !trialRunning.load() &&
            (experiment || (mode != rehabcontrol::NO_HAPTICS && !goRequested.load()));
        if (guiding) {
            for (unsigned int i = 0; i < deviceCount; ++i)
                forces[i] = rehabcontrol::guideToStart(start->start.center, taskPositions[i], taskVelocities[i]);
        }
        else if (canAssist && trialRunning.load() && mode != rehabcontrol::NO_HAPTICS)
        {
            const auto result = rehabcontrol::calculate(
                static_cast<rehabcontrol::Mode>(mode), gains,
                taskPositions[0], taskVelocities[0], taskPositions[1], taskVelocities[1]);
            forces[0] = result.unaffected;
            forces[1] = result.affected;
            if (!std::isfinite(forces[0].length()) || !std::isfinite(forces[1].length())) {
                feedbackMode.store(rehabcontrol::NO_HAPTICS);
                sample.valid = false;
                if (experiment && studyLock.owns_lock()) experiment->abort("nonfinite_force");
            }
        }

        // STEP 5: Map task forces back to device coordinates, then cap at 3 N.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            const bool active = canAssist && trialRunning.load() && !forceFault.load() &&
                feedbackMode.load() == mode && mode != rehabcontrol::NO_HAPTICS &&
                !(i == 0 && mode == rehabcontrol::UNILATERAL);

            if ((guiding || active) && std::isfinite(forces[i].length()))
            {
                forces[i] = workspace.mapping[i].mapForceToDevice(forces[i]);
                sample.rawForce[i] = forces[i];
                const double trialCap = experiment ? (std::min)(maxForce[i], studyConfig.maxForceN) : maxForce[i];
                const double cap = guiding ? (std::min)(trialCap, START_GUIDE_CAP_N) : trialCap;
                sample.saturated[i] = forces[i].length() > cap;
                forces[i] = rehabcontrol::limitMagnitude(forces[i], cap);
            }
            else
            {
                // No haptics, faults and inactive hands command zero force.
                forces[i].zero();
            }
        }

        // STEP 6: Send translational forces. A command fault latches assistance off.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            const bool phaseChanged = guiding ? (trialRunning.load() ||
                (!experiment && previewStart.load() != start) ||
                (experiment && (abortRequested.load() || skipRequested.load()))) : !trialRunning.load();
            if (phaseChanged || feedbackMode.load() != mode || forceFault.load())
                forces[i].zero();
            if (!commandForce(i, forces[i]))
            {
                forceFault.store(true);
                feedbackMode.store(rehabcontrol::NO_HAPTICS);
                zeroAllForces();
                sample.valid = false;
                if (experiment && studyLock.owns_lock()) experiment->abort("force_command_fault");
                lastCommandedForces[0].zero();
                lastCommandedForces[1].zero();
                break;
            }
            lastCommandedForces[i] = forces[i];
        }

        if (experiment && studyLock.owns_lock()) {
            if (recordSample) {
                for (unsigned i=0;i<2;++i) sample.limitedForce[i]=lastCommandedForces[i];
                trialSamples.push_back(sample); // Preallocated; never grows past capacity.
            }
            protocolState.store(experiment->state());
            studyLock.unlock();
        }

        // STEP 7: Preserve position history for the next velocity estimate.
        if (allPositionsValid)
            for (unsigned int i = 0; i < deviceCount; ++i)
                previousPositions[i] = positions[i];
        previousSampleValid = allPositionsValid;
        previousTime = now;
        freqCounterHaptics.signal(1);

        // Once-per-second diagnostics (bench only; console I/O can add jitter).
        if (!experiment && now - lastDiagnostic >= std::chrono::seconds(1))
        {
            for (unsigned int i = 0; i < deviceCount; ++i)
                cout << "D" << i << " pos=" << positions[i].str(3)
                     << " m, status=" << rawPositionStatus[i].load()
                     << ", finite=" << finiteSample[i]
                     << ", last command=" << lastCommandedForces[i].length() << " N; ";
            cout << (forceFault.load() ? " FORCE ERROR" : "") << endl;
            lastDiagnostic = now;
        }
    }

    // Always request zero force before allowing the devices to close.
    zeroAllForces();
    simulationFinished.store(true);
}

// ==============================================================================
// 7. SHUTDOWN
// ==============================================================================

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

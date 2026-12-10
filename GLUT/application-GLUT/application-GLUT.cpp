// ==============================================================================
// Dual-PHANToM haptic controller testing application.
// Physical device 0: right hand; physical device 1: left hand.
// Dominant hand = leader (unaffected); other hand = follower (assisted).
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
#include <stdexcept>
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
constexpr double CAMERA_CENTER_Z_M = 0.0;
constexpr int LEADER_GREY_SWITCH = 0;
// Development-only guard against applying force near the stylus holders.
// This is NOT a hardware dock detector. Verify clearance on the real devices.
constexpr double MIN_DOCK_CLEARANCE_M = 0.015;

// ==============================================================================
// 2. DEVICES, GRAPHICS AND SHARED STATE
// ==============================================================================
// Physical device indices remain fixed; cursor colors follow controller roles.
unsigned int deviceCount = 0;
cHapticDeviceHandler* handler = nullptr;
cGenericHapticDevicePtr hapticDevices[MAX_DEVICES];
cShapeSphere* cursors[MAX_DEVICES] = { nullptr, nullptr };

// Fixed workspace mapping, indexed by PHYSICAL device number.
// Calibrate both devices using Geomagic Touch Diagnostic before launching.
// Fill in measured origins and inkwell positions (meters), and verify that
// both devices have the same Y/Z directions before enabling force output.
// Native origins are unchanged; dock positions measured to 1 mm precision.
// Study verification remains a separate explicit configuration decision.
constexpr bool WORKSPACE_VERIFIED = true;
const cVector3d DEVICE_ORIGIN[MAX_DEVICES] = {
    cVector3d(0, 0, 0), cVector3d(0, 0, 0)
};
const cVector3d DEVICE_DOCK[MAX_DEVICES] = {
    cVector3d(-0.088, 0.0, -0.066), cVector3d(-0.088, 0.0, -0.066)
};
unsigned physicalIndex[MAX_DEVICES] = {0, 1};

// Both devices must be mounted with matching Y and Z directions.
// The X direction is projected out of the planar task.
cVector3d mapPosition(unsigned i, const cVector3d& p)
{
    const auto& origin = DEVICE_ORIGIN[physicalIndex[i]];
    return cVector3d(0, p.y() - origin.y(), p.z() - origin.z());
}
cVector3d mapPlanarVector(const cVector3d& v)
{
    return cVector3d(0, v.y(), v.z());
}
std::atomic<bool> awayFromHolders(false);
// Dock pause preserves the selected manual mode; only a fresh operator action resumes force.
std::atomic<bool> dockPaused(false), resumeRequested(false);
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
// Bounded per-attempt storage; allocated before the servo starts.
constexpr std::size_t TRACE_CAPACITY = 1000000;
std::vector<ex::TraceRow> traceRows;
unsigned traceTrial = 0, traceAttempt = 0;
// Set DATA_SOURCE_DIR to an absolute source directory if __FILE__ is relative.
std::string sourceDirectory() {
#ifdef DATA_SOURCE_DIR
    return DATA_SOURCE_DIR;
#else
    std::string file = __FILE__;
    auto pos = file.find_last_of("/\\");
    bool absolute = !file.empty() && (file[0]=='/' || file[0]=='\\' || (file.size()>1 && file[1]==':'));
    if (absolute && pos != std::string::npos) return file.substr(0,pos);
    // Relative compiler paths cannot safely locate the source at runtime.
    // MSVC: enable /FC, or define DATA_SOURCE_DIR explicitly.
    throw std::runtime_error("Set DATA_SOURCE_DIR or compile with /FC to locate source data folder.");
#endif
}
std::mutex experimentMutex; // Servo uses try_lock; never waits for graphics.
// Shared count of checkpoints passed by both hands; published by the servo.
std::atomic<std::size_t> sharedPassedCheckpoints{0};
std::atomic<ex::State> protocolState(ex::State::WaitingForStart);
std::atomic<bool> goRequested(false), abortRequested(false);
bool testing = false;
// Menus run on the graphics thread, before opening devices or starting the servo.
// Once launched, the experiment pointer and configuration never change under the servo.
enum class Screen { Home, ExperimentSetup, Active };
Screen screen = Screen::Home;
bool handSelected = false;
bool sessionTypeSelected = false;
std::string menuMessage;
cLabel* menuLabels[8] = {};
std::atomic<bool> protocolFailed(false);
unsigned participantSlot = 0;
// Change these constants if the USB enumeration is reversed on your setup.
constexpr unsigned RIGHT_DEVICE = 0, LEFT_DEVICE = 1;
std::atomic<unsigned> leaderDevice(RIGHT_DEVICE);
std::atomic<bool> handednessConfirmed(false);
const char* handName(unsigned i) { return i == LEFT_DEVICE ? "Left" : "Right"; }
cLabel* labelHand[MAX_DEVICES] = {nullptr, nullptr};
cLabel* labelDominance = nullptr;
constexpr double CAMERA_FOV_DEG = 45.0;
std::string trialTitle; // Graphics-thread only.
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
bool showDiagnostics = false; // Graphics thread only; H toggles help and diagnostics.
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

// Reset manual trajectory state without changing feedback mode.
void disarmTrial()
{
    previewStart.store(nullptr);
    goRequested.store(false);
    trialRunning.store(false);
    // Manual path changes do not change the selected feedback mode.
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
        case ex::Phase::Practice: return "Pre-pre test";
        case ex::Phase::PreTest: return "Pre-test";
        case ex::Phase::Familiarization: return "Familiarization";
        case ex::Phase::ConditionTrial: return "Scored trials";
        default: return "Post-test";
    }
}

void prepareStudyTrial()
{
    const auto& trial = experiment->current();
    if (logger && trial.scored()) {
        if (traceTrial == trial.number) ++traceAttempt;
        else { traceTrial = trial.number; traceAttempt = 1; }
        traceRows.clear();
    }
    trialTitle = trial.phase == ex::Phase::Practice ? "Pre-pre test | N: Next stage" :
        trial.phase == ex::Phase::PreTest ? "Pre-test | Trial " + std::to_string(trial.number - 1) + "/3" :
        trial.phase == ex::Phase::PostTest ? "Post-test | Trial " + std::to_string(trial.number - 52) + "/3" :
        "Block " + std::to_string(trial.block) + "/3 | Trial " +
        std::to_string((trial.number - 5) % 16 + 1) + "/16";
    selectStudyPath(trial.shape);
    protocolPath = &trajectoryManager.current();
    trajectoryManager.reset();
    goRequested.store(false);
    abortRequested.store(false);
    sharedPassedCheckpoints.store(0);
    experiment->prepare(*protocolPath);
    protocolState.store(experiment->state());
}

int controllerMode(ex::Condition c)
{
    if (c == ex::Condition::U) return rehabcontrol::UNILATERAL;
    if (c == ex::Condition::B) return rehabcontrol::BILATERAL;
    return rehabcontrol::NO_HAPTICS;
}

// Called with experimentMutex held, or after the servo has stopped.
void saveTrace(bool completed) {
    if (!logger || traceRows.empty()) return;
    logger->save(experiment->current(), traceAttempt, experiment->postTestBlock(), traceRows, completed);
    traceRows.clear();
}
// Graphics thread saves terminal attempts before advancing.
void advanceStudy()
{
    std::lock_guard<std::mutex> lock(experimentMutex);
    try {
        saveTrace(experiment->state() == ex::State::Completed);
        experiment->advance();
        protocolPath = nullptr;
        if (experiment->state() == ex::State::WaitingForStart) prepareStudyTrial();
        else protocolState.store(experiment->state());
    } catch (const std::exception& e) {
        protocolFailed.store(true);
        cerr << "Study stopped: " << e.what() << endl;
    }
}

// Open hardware only after the operator has finished the menu setup.
void releaseDevices()
{
    zeroAllForces();
    for (unsigned i = 0; i < deviceCount; ++i) {
        hapticDevices[i]->close();
        hapticDevices[i].reset();
    }
    deviceCount = 0;
    delete handler;
    handler = nullptr;
}

void openDevices()
{
    handler = new cHapticDeviceHandler();
    if (handler->getNumDevices() < MAX_DEVICES)
        throw std::runtime_error("Two haptic devices are required.");
    for (unsigned i = 0; i < MAX_DEVICES; ++i) {
        handler->getDevice(hapticDevices[i], i);
        if (!hapticDevices[i] || !hapticDevices[i]->open()) {
            hapticDevices[i].reset();
            throw std::runtime_error("Could not open device " + std::to_string(i));
        }
        ++deviceCount;
        const double rated = hapticDevices[i]->getSpecifications().m_maxLinearForce;
        maxForce[i] = std::isfinite(rated) && rated > 0.0
            ? (std::min)(MAX_FORCE_N, rated) : 0.0;
        if (!commandForce(i, cVector3d(0, 0, 0))) forceFault.store(true);
        displayedPositions[i].zero();
        positionOK[i].store(false);
        rawPositionStatus[i].store(false);
    }
    if (forceFault.load()) throw std::runtime_error("Force command fault; restart required.");
}

// Called exactly once on successful launch, before the servo can access the protocol.
void launchSession(bool scheduled)
{
    if (forceFault.load()) {
        menuMessage = "Force command fault - restart required.";
        return;
    }
    if (scheduled && !WORKSPACE_VERIFIED) {
        menuMessage = "Experiment blocked: workspace / driver not verified.";
        return;
    }
    try {
        openDevices();
        if (scheduled) {
            experiment.reset(new ex::ExperimentManager(studyConfig, participantSlot, testing));
            // Validate all scheduled IDs before starting the servo.
            for (const auto& trial : experiment->schedule()) selectStudyPath(trial.shape);
            if (!testing) {
                std::vector<rehabpath::Trajectory> paths;
                for (std::size_t i=0; i<trajectoryManager.count(); ++i) {
                    trajectoryManager.select(i);
                    paths.push_back(trajectoryManager.current());
                }
                traceRows.reserve(TRACE_CAPACITY);
                logger.reset(new ex::DataLogger(sourceDirectory(), participantSlot+1,
                    leaderDevice.load()==LEFT_DEVICE, studyConfig, paths));
            }
            selectStudyPath(experiment->current().shape);
            protocolState.store(experiment->state());
            handednessConfirmed.store(true);

        }
        else {
            trajectoryManager.select(0);
            trajectoryManager.reset();
        }
        feedbackMode.store(rehabcontrol::NO_HAPTICS);
        labelKeys->setText(scheduled ? std::string("Leader grey button: GO   N: End practice   Space: continue/retry   X: Abort   Q: Quit") + (testing ? "   K: Skip" : "") :
            "0/1/2: Mode  P/O: Path  R: Repeat  S: Hand  Space: Resume  Q: Quit");
        labelLimits->setText("Caps D0/D1: " + cStr(maxForce[0], 1) + "/" + cStr(maxForce[1], 1) + " N");
        hapticsThread = new cThread();
        simulationFinished.store(false);
        simulationRunning.store(true);
        hapticsThread->start(updateHaptics, CTHREAD_PRIORITY_HAPTICS);
        screen = Screen::Active;
        for (auto* label : menuLabels) label->setShowEnabled(false);
    }
    catch (const std::exception& e) {
        simulationRunning.store(false);
        simulationFinished.store(true);
        delete hapticsThread;
        hapticsThread = nullptr;
        releaseDevices();
        logger.reset();
        experiment.reset();
        handednessConfirmed.store(false);
        protocolPath = nullptr;
        studyConfig = ex::ExperimentConfig();
        menuMessage = std::string("Setup failed: ") + e.what();
        cerr << menuMessage << endl;
    }
}

int main(int argc, char* argv[])
{
    cout << "CHAI3D - Bimanual Haptic Training" << endl;
    cout << "Select dominant hand and session mode in the home screen." << endl;
    // Application settings are selected in the GUI, not on the command line.
    argc = 1;
    argv[1] = nullptr;
    // Create the GLUT window.
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_RGB | GLUT_DEPTH | GLUT_DOUBLE);
    glutInitWindowSize(windowW, windowH);
    glutCreateWindow("Bimanual Haptic Training");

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
    camera->set(cVector3d(CAMERA_DISTANCE_M, 0.0, CAMERA_CENTER_Z_M),
        cVector3d(0.0, 0.0, CAMERA_CENTER_Z_M),
        cVector3d(0.0, 0.0, 1.0));
    camera->setClippingPlanes(0.01, 10.0);
    camera->setFieldViewAngleDeg(CAMERA_FOV_DEG);

    light = new cDirectionalLight(world);
    world->addChild(light);
    light->setEnabled(true);
    light->setDir(-1.0, 0.0, 0.0);

    // Create both cursors before opening hardware.
    for (unsigned int i = 0; i < MAX_DEVICES; ++i)
    {
        cursors[i] = new cShapeSphere(CURSOR_RADIUS_M);
        world->addChild(cursors[i]);
        // Render the true mapped task position.
        cursors[i]->setLocalPos(cVector3d(0, 0, 0));
        if (i == 0) cursors[i]->m_material->setColorf(1.0f, 1.0f, 1.0f);
        else cursors[i]->m_material->setColorf(1.0f, 0.3f, 0.0f);
    }
    try
    {
        rehabpath::LibraryConfig paths;
        // Use physical trajectory translation from LibraryConfig.
        trajectoryManager.initialize(world, paths);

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
    labelDominance = new cLabel(font);
    labelDominance->m_fontColor.setWhite();
    camera->m_frontLayer->addChild(labelDominance);
    for (unsigned i = 0; i < MAX_DEVICES; ++i) {
        labelHand[i] = new cLabel(font);
        labelHand[i]->setText(i == LEFT_DEVICE ? "L" : "R");
        labelHand[i]->m_fontColor.setWhite();
        camera->m_frontLayer->addChild(labelHand[i]);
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
    // Shared menu labels: centered, keyboard-driven, no task geometry.
    for (auto& label : menuLabels) {
        label = new cLabel(font);
        label->m_fontColor.setWhite();
        camera->m_frontLayer->addChild(label);
    }
    atexit(close);
    // The servo is started by launchSession(), never by the home screen.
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

// Consume all menu keys here so none can reach the live controller.
void menuKey(unsigned char key)
{
    if (key == 'q' || key == 'Q' || key == 27) { exit(0); }
    menuMessage.clear();
    if (screen == Screen::Home) {
        if (key == 'l' || key == 'L' || key == 'r' || key == 'R') {
            leaderDevice.store((key == 'l' || key == 'L') ? LEFT_DEVICE : RIGHT_DEVICE);
            handSelected = true;
        }
        else if (key == 'p' || key == 'P' || key == 'e' || key == 'E') {
            if (!handSelected) { menuMessage = "Select your dominant hand first."; return; }
            if (key == 'p' || key == 'P') launchSession(false);
            else screen = Screen::ExperimentSetup;
        }
        return;
    }
    // Existing protocol inputs only; extend this screen with future study questions.
    if (key == 8 || key == 127) { screen = Screen::Home; return; }
    if (key == 't' || key == 'T') { testing = true; sessionTypeSelected = true; }
    if (key == 'n' || key == 'N') { testing = false; sessionTypeSelected = true; }
    if (key == '+' || key == '=') participantSlot = (participantSlot + 1) % 12;
    if (key == '-' || key == '_') participantSlot = (participantSlot + 11) % 12;
    if (key == ' ') {
        if (!sessionTypeSelected) menuMessage = "Select test or normal experiment first.";
        else launchSession(true);
    }
}

void drawMenu()
{
    trajectoryManager.setVisible(false);
    for (unsigned i = 0; i < MAX_DEVICES; ++i) {
        cursors[i]->setShowEnabled(false);
        labelHand[i]->setShowEnabled(false);
    }
    for (auto* label : {labelRates, labelMode, labelKeys, labelDevices, labelLimits,
                        labelPath, labelTrial, labelDominance, transitionTitle,
                        transitionStage, transitionPrompt}) label->setShowEnabled(false);
    std::string lines[8];
    const std::string hand = handSelected ? handName(leaderDevice.load()) : "Not selected";
    if (screen == Screen::Home) {
        lines[0] = "BIMANUAL HAPTIC TRAINING";
        lines[2] = "1. Dominant hand: " + hand;
        lines[3] = "[L] Left     [R] Right";
        lines[4] = "2. Select mode";
        lines[5] = "[P] Preview     [E] Experiment";
        lines[7] = menuMessage.empty() ? "[Q] Quit" : menuMessage;
    }
    else {
        lines[0] = "EXPERIMENT SETUP";
        lines[1] = "Dominant hand: " + hand;
        lines[2] = std::string("Session: ") + (sessionTypeSelected ? (testing ? "Test" : "Normal") : "Not selected");
        lines[3] = "[T] Test     [N] Normal";
        lines[4] = testing ? "Block order: randomized for this session" : "Participant slot: " + std::to_string(participantSlot + 1) + " / 12  [- / +]";
        lines[5] = "[SPACE] Start     [BACKSPACE] Home     [Q] Quit";
        lines[7] = menuMessage.empty() && !WORKSPACE_VERIFIED ?
            "Workspace / driver verification required before experiment." : menuMessage;
    }
    for (unsigned i = 0; i < 8; ++i) {
        auto* label = menuLabels[i];
        label->setText(lines[i]);
        label->setShowEnabled(!lines[i].empty());
        label->m_fontColor.setWhite();
        if (i == 7 && (!menuMessage.empty() || (screen == Screen::ExperimentSetup && !WORKSPACE_VERIFIED)))
            label->m_fontColor.setOrange();
        label->setLocalPos((windowW - label->getWidth()) / 2.0, windowH / 2.0 + 155 - 44 * static_cast<int>(i));
    }
    camera->renderView(windowW, windowH);
    glutSwapBuffers();
    glFinish();
    freqCounterGraphics.signal(1);
}

void keySelect(unsigned char key, int x, int y)
{
    if (screen != Screen::Active) { menuKey(key); return; }
    if (key == 'h' || key == 'H') { showDiagnostics = !showDiagnostics; return; }
    if (key == 's' || key == 'S') {
        if (experiment && handednessConfirmed.load()) {
            cout << "Dominant hand is locked for this session." << endl;
            return;
        }
        // Disable assistance before changing roles. Re-select 1 or 2 to resume.
        feedbackMode.store(rehabcontrol::NO_HAPTICS);
        resumeRequested.store(false);
        leaderDevice.store(1 - leaderDevice.load());
        if (!experiment) { disarmTrial(); trajectoryManager.reset(); }
        cout << "Dominant hand: " << handName(leaderDevice.load()) << endl;
        return;
    }
    if (key == 'q' || key == 'Q' || key == 27) exit(0);
    if (experiment) {
        if (protocolFailed.load()) return;
        if (protocolState.load() == ex::State::PostTestChoice) {
            std::lock_guard<std::mutex> lock(experimentMutex);
            if (key >= '1' && key <= '3') experiment->choosePostTestBlock(key - '0');
            else if (key == ' ' && experiment->confirmPostTest()) prepareStudyTrial();
            return;
        }
        if (testing && (key == 'k' || key == 'K')) {
            std::lock_guard<std::mutex> lock(experimentMutex);
            if (experiment->skipTrial()) {
                trialRunning.store(false);
                feedbackMode.store(rehabcontrol::NO_HAPTICS);
                protocolPath = nullptr;
                abortRequested.store(false);
                sharedPassedCheckpoints.store(0);
                if (experiment->state() == ex::State::WaitingForStart) prepareStudyTrial();
                else protocolState.store(experiment->state());
            }
            return;
        }
        if (key == 'n' || key == 'N') {
            std::lock_guard<std::mutex> lock(experimentMutex);
            if (experiment->finishPractice()) {
                protocolPath = nullptr;
                trialRunning.store(false);
                feedbackMode.store(rehabcontrol::NO_HAPTICS);
                sharedPassedCheckpoints.store(0);
                abortRequested.store(false);
                protocolState.store(experiment->state());
            }
        } else if (key == 'x' || key == 'X') {
            const auto state = protocolState.load();
            if (state == ex::State::Running || state == ex::State::Ready || state == ex::State::WaitingForStart)
                abortRequested.store(true);
        } else if (key == ' ') {
            const auto state = protocolState.load();
            if (state == ex::State::Aborted) advanceStudy();
            else if (state == ex::State::StageComplete) {
                std::lock_guard<std::mutex> lock(experimentMutex);
                experiment->acknowledgeStage();
                protocolState.store(experiment->state());
            }
            else if (state == ex::State::Rest) {
                std::lock_guard<std::mutex> lock(experimentMutex);
                experiment->endRest(); prepareStudyTrial();
            }
        }
        return;
    }
    if (key == ' ') {
        if (dockPaused.load() && awayFromHolders.load() &&
            feedbackMode.load() != rehabcontrol::NO_HAPTICS) {
            resumeRequested.store(true);
            cout << "Resume requested; servo will check current safety conditions." << endl;
        }
        return;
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
    if (mode != rehabcontrol::NO_HAPTICS) {
        if (forceFault.load()) { cout << "Blocked: latched force fault." << endl; return; }
        if (!rawPositionStatus[0].load() || !rawPositionStatus[1].load() ||
            !positionOK[0].load() || !positionOK[1].load()) {
            cout << "Blocked: invalid device position/status." << endl; return;
        }
        if (!awayFromHolders.load()) { cout << "Blocked: stylus near dock." << endl; return; }
        if (maxForce[0] <= 0.0 || maxForce[1] <= 0.0) {
            cout << "Blocked: invalid device force limit." << endl; return;
        }
    }
    feedbackMode.store(mode);
    resumeRequested.store(mode != rehabcontrol::NO_HAPTICS);
    cout << "Feedback mode: " << modeName(mode) << endl;
}

void graphicsTimer(int data)
{
    glutPostRedisplay();

    glutTimerFunc(GRAPHICS_INTERVAL_MS, graphicsTimer, 0);
}

void updateGraphics(void)
{
    if (screen != Screen::Active) { drawMenu(); return; }
    if (experiment && handednessConfirmed.load() && !protocolFailed.load()) {
        const auto state = protocolState.load();
        if (state == ex::State::Completed) advanceStudy();
    }
    // Only the graphics thread modifies scene objects.
    cVector3d snapshot[MAX_DEVICES];
    {
        std::lock_guard<std::mutex> lock(poseMutex);
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            snapshot[i] = displayedPositions[i];
            // Render the true mapped position without a visual offset.
            cursors[i]->setLocalPos(snapshot[i]);
        }
    }
    const unsigned leader = leaderDevice.load();
    const unsigned follower = 1 - leader;
    const bool choosingHand = experiment && !handednessConfirmed.load();
    // Project the planar cursor positions into the front-layer pixel coordinates.
    // Camera looks along -X with +Z up; +Y is screen right.
    const double pixelsPerMeter = windowH / (2.0 * CAMERA_DISTANCE_M *
        std::tan(CAMERA_FOV_DEG * 3.141592653589793 / 360.0));
    for (unsigned i = 0; i < MAX_DEVICES; ++i) {
        const bool dominant = i == leader;
        cursors[i]->m_material->setColorf(1.0f, dominant ? 1.0f : 0.3f, dominant ? 1.0f : 0.0f);
        if (dominant) labelHand[i]->m_fontColor.setWhite();
        else labelHand[i]->m_fontColor.setOrange();
        const double x = windowW / 2.0 + snapshot[i].y() * pixelsPerMeter;
        const double y = windowH / 2.0 + (snapshot[i].z() - CAMERA_CENTER_Z_M) * pixelsPerMeter;
        // Opposite vertical offsets keep L and R readable when cursors overlap.
        const double offset = CURSOR_RADIUS_M * pixelsPerMeter + 5.0;
        labelHand[i]->setLocalPos(x - labelHand[i]->getWidth() / 2.0,
            y + (i == LEFT_DEVICE ? offset : -offset - labelHand[i]->getHeight()));
    }
    std::string handPrompt = std::string("Dominant: ") + handName(leader) + " hand";
    if (!experiment || choosingHand)
        handPrompt += std::string(" | S: switch to ") + handName(follower);
    if (choosingHand) handPrompt += " | SPACE: confirm";
    labelDominance->setText(handPrompt);
    labelDominance->setLocalPos(15, windowH - 90);
    // Update preview using mapped positions. Only the application controls forces.
    const bool valid = positionOK[0].load() && positionOK[1].load() &&
                       awayFromHolders.load() && !forceFault.load();
    if (!experiment) {
        const bool wasRunning = trajectoryManager.running();
        // Automatically request trajectory start when both cursors reach its start.
        const auto& start = trajectoryManager.current().start;
        const bool autoGo = valid && start.contains(snapshot[0]) && start.contains(snapshot[1]);
        trajectoryManager.update(snapshot[leader], snapshot[follower], valid, autoGo);
        previewStart.store(trajectoryManager.state() == rehabtrajectory::TrajectoryManager::TrialState::WAIT_FOR_START
            ? &trajectoryManager.current() : nullptr);
        if (wasRunning && !trajectoryManager.running()) disarmTrial();
        else trialRunning.store(trajectoryManager.running());
        const auto state = trajectoryManager.state();
        const char* message = state == rehabtrajectory::TrajectoryManager::TrialState::COMPLETE ? "Complete - R to repeat" :
            state == rehabtrajectory::TrajectoryManager::TrialState::ABORTED ? "Aborted - R to reset" :
            trajectoryManager.running() ? "Tracing" : "Move both cursors to start";
        labelTrial->setText(message);
    } else {
        const auto state = protocolState.load();
        const auto passed = sharedPassedCheckpoints.load();
        if (state == ex::State::Running || state == ex::State::Completed || state == ex::State::Aborted)
            trajectoryManager.setCheckpointProgress(passed, passed);
        else
            trajectoryManager.setCheckpointProgress(0, 0);
        const char* message = state == ex::State::Ready ? "Ready - press the leader grey button" :
            state == ex::State::Running ? "GO - follow arrows" :
            state == ex::State::Completed ? "Complete" :
            state == ex::State::Aborted ? "Aborted - SPACE to retry" :
            state == ex::State::Rest ? "SPACE to continue" :
            state == ex::State::SessionComplete ? "Session complete" : "Move both cursors to start";
        labelTrial->setText(protocolFailed.load() ? "PROTOCOL ERROR - session stopped" : choosingHand ? "Confirm dominant hand before starting" : trialTitle + " | " + message);
    }
    labelMode->setText(experiment ? std::string("EXPERIMENT") : std::string("BENCH: ") + modeName(feedbackMode.load()) +
        (dockPaused.load() && feedbackMode.load() != rehabcontrol::NO_HAPTICS ?
            (awayFromHolders.load() ? " | PAUSED - SPACE to resume" : " | PAUSED - clear holders") : ""));
    labelPath->setText(trajectoryManager.current().name);
    labelMode->setLocalPos(15, windowH - 30);
    labelPath->setLocalPos(15, windowH - 60);
    labelTrial->setLocalPos(15, windowH - 120);

    // Show faults even when the optional diagnostics are hidden.
    std::string warning;
    if (forceFault.load()) warning = "FORCE ERROR - assistance disabled";
    else if (protocolFailed.load()) warning = "PROTOCOL ERROR - session stopped";
    else if (!positionOK[0].load() || !positionOK[1].load() ||
             !rawPositionStatus[0].load() || !rawPositionStatus[1].load())
        warning = "DEVICE STATUS INVALID - check devices";
    labelDevices->setText(warning);
    labelDevices->m_fontColor.setRed();
    labelDevices->setLocalPos(15, windowH - 150);

    // Optional help and diagnostics are kept away from the task geometry.
    labelKeys->setLocalPos(15, 45);
    labelLimits->setLocalPos(15, 75);
    labelRates->setText(showDiagnostics ?
        cStr(freqCounterGraphics.getFrequency(), 0) + " Hz graphics / " +
        cStr(freqCounterHaptics.getFrequency(), 0) + " Hz haptics | H: hide help" :
        "H: Help");
    labelRates->setLocalPos(15, 15);

    // Rest is a real protocol state: no path, cursors, or trial overlays.
    const bool transition = experiment && !choosingHand && !protocolFailed.load() &&
        (protocolState.load() == ex::State::Rest || protocolState.load() == ex::State::StageComplete || protocolState.load() == ex::State::PostTestChoice || protocolState.load() == ex::State::SessionComplete);
    trajectoryManager.setVisible(!transition);
    for (unsigned i = 0; i < deviceCount; ++i) {
        cursors[i]->setShowEnabled(!transition);
        labelHand[i]->setShowEnabled(!transition && positionOK[i].load());
    }
    for (auto* label : {labelRates, labelMode, labelPath, labelTrial, labelDominance})
        label->setShowEnabled(!transition);
    labelKeys->setShowEnabled(!transition && showDiagnostics);
    labelLimits->setShowEnabled(!transition && showDiagnostics);
    labelDevices->setShowEnabled(!warning.empty());
    for (auto* label : {transitionTitle, transitionStage, transitionPrompt})
        label->setShowEnabled(transition);
    if (transition) {
        if (protocolState.load() == ex::State::SessionComplete) {
            transitionTitle->setText("EXPERIMENT COMPLETE");
            transitionStage->setText("Thank you for participating");
            transitionPrompt->setText("Q: Quit");
        } else if (protocolState.load() == ex::State::PostTestChoice) {
            const unsigned selected = experiment->postTestBlock();
            transitionTitle->setText("POST-TEST: Which training block do you prefer?");
            transitionStage->setText("[1] Block 1     [2] Block 2     [3] Block 3");
            transitionPrompt->setText(selected ? "Selected: Block " + std::to_string(selected) +
                " | SPACEBAR to start" : "Select a block to continue");
        } else if (protocolState.load() == ex::State::StageComplete) {
            const auto& completed = experiment->current();
            transitionTitle->setText(completed.phase == ex::Phase::PreTest ? "PRE-TEST COMPLETE" :
                completed.phase == ex::Phase::PostTest ? "POST-TEST COMPLETE" :
                "BLOCK " + std::to_string(completed.block) + " COMPLETE");
            transitionStage->setText(completed.phase == ex::Phase::ConditionTrial ? (testing ? "16 trials finished or skipped" : "All 16 trials completed") : (testing ? "3 trials finished or skipped" : "All 3 trials completed"));
            transitionPrompt->setText("Press SPACEBAR to continue");
        } else {
            const auto& next = experiment->current();
            transitionTitle->setText(next.block ? "BLOCK " + std::to_string(next.block) + " OF 3" : std::string(stageName(next.phase)));
            transitionStage->setText(next.phase == ex::Phase::Practice ?
                "Straight line | Repeat until N" : next.block ? "16 trials" : "3 trajectories");
            transitionPrompt->setText("Press SPACEBAR to continue");
        }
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
    // Preview and experiment use the same controller gains from RehabilitationController.h.
    const rehabcontrol::Gains gains;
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
        const bool sessionReady = !experiment || handednessConfirmed.load();
        const unsigned leader = leaderDevice.load();
        const unsigned follower = 1 - leader;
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
            // require successful current read status; scheduled studies also require workspace verification.
            rawPositionStatus[i].store(status);
            allStatusVerified = allStatusVerified && status;
            clearOfHolders = clearOfHolders && finiteSample[i] &&
                (positions[i] - DEVICE_DOCK[physicalIndex[i]]).length() > MIN_DOCK_CLEARANCE_M;
            positionOK[i].store(finiteSample[i]);
            allPositionsValid = allPositionsValid && finiteSample[i];
        }

        awayFromHolders.store(clearOfHolders);

        // STEP 2: Estimate raw velocities using consecutive valid samples.
        const auto now = Clock::now();
        const double dt = std::chrono::duration<double>(now - previousTime).count();
        bool validVelocity = allPositionsValid && allStatusVerified && previousSampleValid &&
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
            if (finiteSample[i]) taskPositions[i] = mapPosition(i, positions[i]);
            if (validVelocity) taskVelocities[i] = mapPlanarVector(velocities[i]);
        }
        // Share mapped positions with graphics without waiting on its mutex.
        if (poseMutex.try_lock())
        {
            for (unsigned int i = 0; i < deviceCount; ++i)
                if (finiteSample[i]) displayedPositions[i] = taskPositions[i];
            poseMutex.unlock();
        }

        // STEP 4: Compute the selected control law once per servo iteration.
        // Invalid samples, timing gaps and faults still disarm assistance.
        const bool healthy = (!experiment || WORKSPACE_VERIFIED) && allStatusVerified &&
            validVelocity && !forceFault.load() &&
            maxForce[0] > 0.0 && maxForce[1] > 0.0;
        // A dock encounter pauses manual output, not the selected condition.
        // Consume resume requests even when unsafe, so no deferred auto-resume occurs.
        if (!experiment) {
            const bool resume = resumeRequested.exchange(false);
            if (!clearOfHolders || !healthy) dockPaused.store(true);
            else if (resume) dockPaused.store(false);
        }
        const bool canAssist = healthy && clearOfHolders &&
            (experiment || !dockPaused.load());
        if (!healthy || (experiment && !canAssist))
            feedbackMode.store(rehabcontrol::NO_HAPTICS);

        // Manual mode needs no stylus button. Scheduled trials retain their GO input.
        bool pressed = false;
        if (experiment && sessionReady) {
            bool down = false;
            const bool read = hapticDevices[leader]->getUserSwitch(LEADER_GREY_SWITCH, down);
            pressed = read && down && buttonReleased;
            buttonReleased = read && !down;
        }

        // Protocol timing is driven by synchronized servo samples, not graphics.
        ex::Sample sample;
        std::unique_lock<std::mutex> studyLock(experimentMutex, std::defer_lock);
        if (experiment && sessionReady) {
            trialRunning.store(false);
            feedbackMode.store(rehabcontrol::NO_HAPTICS);
            if (studyLock.try_lock() && !protocolFailed.load()) {
                sample.time = std::chrono::duration<double>(now-sessionStart).count();
                sample.valid = canAssist && maxForce[0]>0 && maxForce[1]>0;
                for (unsigned i=0;i<2;++i) {
                    const unsigned physical = i == 0 ? leader : follower;
                    sample.position[i]=taskPositions[physical]; sample.velocity[i]=taskVelocities[physical];
                    sample.rawPosition[i]=positions[physical];
                }
                const auto before = experiment->state();
                // Capture targets BEFORE update: the sample that enters a gate
                // still belongs to the segment ending at that gate.
                const auto& progress = experiment->events();
                const unsigned leftRole = leader == LEFT_DEVICE ? 0 : 1;
                const unsigned rightRole = 1-leftRole;
                const std::size_t leftTarget = progress.hand[leftRole].nextCheckpoint;
                const std::size_t rightTarget = progress.hand[rightRole].nextCheckpoint;
                const bool leftFinished = progress.hand[leftRole].finished;
                const bool rightFinished = progress.hand[rightRole].finished;
                // While waiting, invalid startup/dock samples do not constitute a trial.
                if (abortRequested.exchange(false)) experiment->abort();
                if (before == ex::State::Running || sample.valid) experiment->update(sample);
                // A latched force fault must not leave the protocol waiting indefinitely.
                if (forceFault.load()) experiment->abort("force_command_fault");
                if (pressed && sample.valid) experiment->go(sample.time);
                auto state = experiment->state();
                // Valid synchronized positions only, from GO to terminal sample.
                // No disk I/O or allocation in this servo branch.
                if (logger && (before == ex::State::Running || state == ex::State::Running) &&
                    experiment->current().scored() && sample.valid && std::isfinite(experiment->events().go)) {
                    if (traceRows.size() >= TRACE_CAPACITY - 1 && state == ex::State::Running) {
                        experiment->abort("trace_buffer_full");
                        state = experiment->state();
                    } else {
                        traceRows.push_back(ex::TraceRow{sample.time-experiment->events().go,
                            taskPositions[LEFT_DEVICE].y(), taskPositions[LEFT_DEVICE].z(),
                            taskPositions[RIGHT_DEVICE].y(), taskPositions[RIGHT_DEVICE].z(),
                            leftTarget, rightTarget, leftFinished, rightFinished});
                    }
                }
                if (state == ex::State::Running) {
                    trialRunning.store(true);
                    feedbackMode.store(controllerMode(experiment->requestedCondition()));
                }
            }
        }
        const int mode = feedbackMode.load();
        // Scheduled assistance only during an active trial, never during menus or rest.
        const bool controlEnabled = canAssist && (!experiment || (studyLock.owns_lock() && trialRunning.load() && !abortRequested.load() && !protocolFailed.load()));
        if (controlEnabled && mode != rehabcontrol::NO_HAPTICS)
        {
            const auto result = rehabcontrol::calculate(
                static_cast<rehabcontrol::Mode>(mode), gains,
                taskPositions[leader], taskVelocities[leader], taskPositions[follower], taskVelocities[follower]);
            forces[leader] = result.unaffected;
            forces[follower] = result.affected;
            if (!std::isfinite(forces[0].length()) || !std::isfinite(forces[1].length())) {
                feedbackMode.store(rehabcontrol::NO_HAPTICS);
                sample.valid = false;
                if (experiment && studyLock.owns_lock()) experiment->abort("nonfinite_force");
            }
        }

        // STEP 5: Map task forces back to device coordinates, then cap at 3 N.
        for (unsigned int i = 0; i < deviceCount; ++i)
        {
            const bool active = controlEnabled && !forceFault.load() &&
                feedbackMode.load() == mode && mode != rehabcontrol::NO_HAPTICS &&
                !(i == leader && mode == rehabcontrol::UNILATERAL);

            if (active && std::isfinite(forces[i].length()))
            {
                forces[i] = mapPlanarVector(forces[i]);
                const unsigned role = i == leader ? 0 : 1;
                sample.rawForce[role] = forces[i];
                // Same device-specific force ceiling in both modes.
                const double cap = maxForce[i];
                sample.saturated[role] = forces[i].length() > cap;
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
            if ((experiment && (!controlEnabled || abortRequested.load() || protocolFailed.load())) || leaderDevice.load() != leader || feedbackMode.load() != mode || forceFault.load())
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
            const auto& events = experiment->events();
            sharedPassedCheckpoints.store((std::min)(events.hand[0].nextCheckpoint,
                                                     events.hand[1].nextCheckpoint));
            protocolState.store(experiment->state());
            studyLock.unlock();
        }

        // STEP 7: Preserve position history for the next velocity estimate.
        if (allPositionsValid)
            for (unsigned int i = 0; i < deviceCount; ++i)
                previousPositions[i] = positions[i];
        previousSampleValid = allPositionsValid && allStatusVerified;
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

    // Servo has sent zero force and stopped. Preserve partial attempt on quit.
    if (logger && experiment && !protocolFailed.load()) {
        try { saveTrace(experiment->state() == ex::State::Completed); }
        catch (const std::exception& e) { cerr << "Final data save failed: " << e.what() << endl; }
    }
    releaseDevices();
    delete hapticsThread;
    delete world;
}

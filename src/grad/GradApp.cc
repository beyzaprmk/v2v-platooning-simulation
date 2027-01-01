//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

#include "GradApp.h"

#include <sstream>

#include "plexe/messages/MergePlatoonRequest_m.h"

using namespace veins;

namespace v2v {

using namespace plexe;

Define_Module(GradApp);

void GradApp::initialize(int stage)
{
    GeneralPlatooningApp::initialize(stage);

    if (stage == 1) {
        feedCaccFromBeacons = par("feedCaccFromBeacons").boolValue();
        leaveTimeout = par("leaveTimeout").doubleValue();
        leaveHeadway = par("leaveHeadway").doubleValue();
        beaconsFromFrontOut.setName("beaconsFromFront");
        leaveTimeoutMsg = new cMessage("leaveTimeout");
        leaveCheckMsg = new cMessage("leaveCheck");
        gapOpenRate = par("gapOpenRate").doubleValue();
        spacingStepMsg = new cMessage("spacingStep");
        // per-car vectors (speed, distance, ...) every 0.1 s, used for the telemetry CSV
        enableLogging();
        if (par("joinPosition").intValue() >= 1) middleJoin = new JoinInMiddle(this);
    }
}

GradApp::~GradApp()
{
    delete middleJoin;
    middleJoin = nullptr;
    cancelAndDelete(leaveTimeoutMsg);
    leaveTimeoutMsg = nullptr;
    cancelAndDelete(leaveCheckMsg);
    leaveCheckMsg = nullptr;
    cancelAndDelete(spacingStepMsg);
    spacingStepMsg = nullptr;
}

void GradApp::finish()
{
    recordScalar("beaconsFromLeader", beaconsFromLeader);
    recordScalar("beaconsFromFront", beaconsFromFront);
    recordScalar("beaconsTotal", beaconsTotal);
    EV_INFO << "vehicle " << positionHelper->getId() << " received " << beaconsTotal << " beacons (" << beaconsFromLeader << " from its leader, " << beaconsFromFront << " from the car in front)\n";
    GeneralPlatooningApp::finish();
}

std::string GradApp::sumoId(int vehicleId) const
{
    cModule* traffic = getModuleByPath("<root>.traffic");
    std::stringstream ss;
    ss << traffic->par("platooningVType").stdstringValue() << "." << vehicleId;
    return ss.str();
}

void GradApp::logVehicleData(bool crashed)
{
    // Plexe ends the simulation at the first crash. Keep running, so that
    // BrakingNoV2V shows every collision; SUMO's collision output records them.
    GeneralPlatooningApp::logVehicleData(false);
}

// ------------------------------------------------------------------ beacons

void GradApp::onPlatoonBeacon(const PlatooningBeacon* pb)
{
    // join / merge maneuvers look at beacons too
    GeneralPlatooningApp::onPlatoonBeacon(pb);
    if (middleJoin) middleJoin->onPlatoonBeacon(pb);

    beaconsTotal++;
    if (positionHelper->isInSamePlatoon(pb->getVehicleId()) && !positionHelper->isLeader()) {
        if (pb->getVehicleId() == positionHelper->getLeaderId()) beaconsFromLeader++;
        if (pb->getVehicleId() == positionHelper->getFrontId()) {
            beaconsFromFront++;
            beaconsFromFrontOut.record(beaconsFromFront);
        }
    }

    if (feedCaccFromBeacons && getPlatoonRole() == PlatoonRole::FOLLOWER) feedCacc(pb);
    // note: the beacon is deleted by GeneralPlatooningApp::handleLowerMsg
}

void GradApp::feedCacc(const PlatooningBeacon* pb)
{
    // same as SimplePlatooningApp::onPlatoonBeacon: this is where received
    // V2V data goes into the CACC running inside SUMO
    if (!positionHelper->isInSamePlatoon(pb->getVehicleId())) return;
    int leaderId = virtualLeaderId >= 0 ? virtualLeaderId : positionHelper->getLeaderId();
    if (pb->getVehicleId() == leaderId) {
        plexeTraciVehicle->setLeaderVehicleData(pb->getControllerAcceleration(), pb->getAcceleration(), pb->getSpeed(), pb->getPositionX(), pb->getPositionY(), pb->getTime());
    }
    if (pb->getVehicleId() == positionHelper->getFrontId()) {
        plexeTraciVehicle->setFrontVehicleData(pb->getControllerAcceleration(), pb->getAcceleration(), pb->getSpeed(), pb->getPositionX(), pb->getPositionY(), pb->getTime());
    }
    struct VEHICLE_DATA vehicleData;
    vehicleData.index = positionHelper->getMemberPosition(pb->getVehicleId());
    vehicleData.acceleration = pb->getAcceleration();
    vehicleData.length = pb->getLength();
    vehicleData.positionX = pb->getPositionX();
    vehicleData.positionY = pb->getPositionY();
    vehicleData.speed = pb->getSpeed();
    vehicleData.time = pb->getTime();
    vehicleData.u = pb->getControllerAcceleration();
    vehicleData.speedX = pb->getSpeedX();
    vehicleData.speedY = pb->getSpeedY();
    vehicleData.angle = pb->getAngle();
    plexeTraciVehicle->setVehicleData(&vehicleData);
}

// ------------------------------------------------------- maneuver messages

void GradApp::onManeuverMessage(ManeuverMessage* mm)
{
    if (auto* m = dynamic_cast<OpenGap*>(mm)) {
        handleOpenGap(m);
        delete mm;
    }
    else if (auto* m = dynamic_cast<LeavePlatoonRequest*>(mm)) {
        handleLeaveRequest(m);
        delete mm;
    }
    else if (auto* m = dynamic_cast<LeavePlatoonResponse*>(mm)) {
        handleLeaveResponse(m);
        delete mm;
    }
    else if (auto* m = dynamic_cast<LeavePlatoonDone*>(mm)) {
        handleLeaveDone(m);
        delete mm;
    }
    else if (middleJoin && !activeManeuver && !dynamic_cast<MergePlatoonRequest*>(mm)) {
        // join messages go to JoinInMiddle instead of Plexe's JoinAtBack. Once
        // a maneuver is active, Plexe routes the messages to it by itself.
        middleJoin->onManeuverMessage(mm);
        delete mm;
    }
    else {
        // join / merge messages; this deletes mm
        GeneralPlatooningApp::onManeuverMessage(mm);
    }
}

void GradApp::handleOpenGap(const OpenGap* msg)
{
    if (getPlatoonRole() != PlatoonRole::FOLLOWER) return;
    if (msg->getVehicleId() != positionHelper->getLeaderId()) return;
    if (msg->getKeepSpacing()) {
        LOG << positionHelper->getId() << " following gap opener " << msg->getOpenerId() << " until the joiner is in\n";
        virtualLeaderId = msg->getOpenerId();
        return;
    }
    if (normalSpacing < 0) normalSpacing = plexeTraciVehicle->getCACCConstantSpacing();
    double spacing = msg->getSpacing() > 0 ? msg->getSpacing() : normalSpacing;
    LOG << positionHelper->getId() << " opening the gap to " << spacing << " m (asked by leader)\n";
    // PREPARE_GAP: grow the spacing a little every 0.1 s. Jumping straight
    // to 30 m makes this car brake hard, and the car behind (whose CACC also
    // listens to the leader, which keeps its speed) gets too close.
    if (currentSpacing < 0) currentSpacing = plexeTraciVehicle->getCACCConstantSpacing();
    if (msg->getSpacing() <= 0) {
        // closing: done at once, see JoinInMiddle::handleMoveToPositionAck
        cancelEvent(spacingStepMsg);
        currentSpacing = targetSpacing = normalSpacing;
        plexeTraciVehicle->setCACCConstantSpacing(normalSpacing);
        return;
    }
    targetSpacing = spacing;
    gapOpened = (spacing != normalSpacing);
    if (!spacingStepMsg->isScheduled()) scheduleAt(simTime() + 0.1, spacingStepMsg);
}

void GradApp::handleUpdatePlatoonFormation(const UpdatePlatoonFormation* msg)
{
    GeneralPlatooningApp::handleUpdatePlatoonFormation(msg);
    // a car joined in front of us: close the gap we opened for it
    if (msg->getVehicleId() == positionHelper->getLeaderId()) virtualLeaderId = -1;
    if (gapOpened && getPlatoonRole() == PlatoonRole::FOLLOWER && msg->getVehicleId() == positionHelper->getLeaderId()) {
        LOG << positionHelper->getId() << " formation changed, back to normal spacing " << normalSpacing << " m\n";
        cancelEvent(spacingStepMsg);
        plexeTraciVehicle->setCACCConstantSpacing(normalSpacing);
        currentSpacing = normalSpacing;
        targetSpacing = normalSpacing;
        gapOpened = false;
    }
}

// ------------------------------------------------------------ leave: follower

void GradApp::startLeaveManeuver(int lane, const std::string& exitEdge)
{
    Enter_Method_Silent();
    if (getPlatoonRole() != PlatoonRole::FOLLOWER || leaveState != LeaveState::IDLE) {
        LOG << positionHelper->getId() << " cannot leave: not a follower or already leaving\n";
        return;
    }
    leaveLane = lane;
    leaveExitEdge = exitEdge;
    oldLeaderId = positionHelper->getLeaderId();
    oldPlatoonId = positionHelper->getPlatoonId();

    LeavePlatoonRequest* req = new LeavePlatoonRequest("LeavePlatoonRequest");
    fillManeuverMessage(req, positionHelper->getId(), positionHelper->getExternalId(), oldPlatoonId, oldLeaderId);
    req->setLeaveLane(lane);
    LOG << positionHelper->getId() << " sending LeavePlatoonRequest to leader " << oldLeaderId << "\n";
    sendUnicast(req, oldLeaderId, req->getKind());
    leaveState = LeaveState::WAIT_REPLY;
    scheduleAt(simTime() + leaveTimeout, leaveTimeoutMsg);
}

void GradApp::handleLeaveResponse(const LeavePlatoonResponse* msg)
{
    if (leaveState != LeaveState::WAIT_REPLY) return;
    if (msg->getVehicleId() != oldLeaderId) return;
    cancelEvent(leaveTimeoutMsg);

    if (!msg->getPermitted()) {
        LOG << positionHelper->getId() << " leader refused the leave request, staying in the platoon\n";
        leaveState = LeaveState::IDLE;
        return;
    }

    // EXECUTE: stop using V2V data, keep a safe radar-based gap, change lane
    LOG << positionHelper->getId() << " leave permitted: switching to ACC and moving to lane " << leaveLane << "\n";
    setPlatoonRole(PlatoonRole::NONE);
    plexeTraciVehicle->setACCHeadwayTime(leaveHeadway);
    plexeTraciVehicle->setCruiseControlDesiredSpeed(mobility->getSpeed());
    plexeTraciVehicle->setActiveController(ACC);
    if (!leaveExitEdge.empty()) traciVehicle->changeTarget(leaveExitEdge);
    if (leaveLane >= 0) plexeTraciVehicle->setFixedLane(leaveLane);
    leaveState = LeaveState::CHANGING_LANE;
    scheduleAt(simTime() + 0.1, leaveCheckMsg);
}

void GradApp::startJoinManeuver(int platoonId, int leaderId, int position)
{
    if (!middleJoin) {
        GeneralPlatooningApp::startJoinManeuver(platoonId, leaderId, position);
        return;
    }
    ASSERT(getPlatoonRole() == PlatoonRole::NONE);
    ASSERT(!isInManeuver());
    JoinManeuverParameters params;
    params.platoonId = platoonId;
    params.leaderId = leaderId;
    params.position = position;
    middleJoin->startManeuver(&params);
}

void GradApp::handleSelfMsg(cMessage* msg)
{
    if (middleJoin && middleJoin->handleSelfMsg(msg)) return;
    if (msg == spacingStepMsg) {
        double step = gapOpenRate * 0.1;
        if (currentSpacing < targetSpacing) currentSpacing = std::min(targetSpacing, currentSpacing + step);
        else currentSpacing = std::max(targetSpacing, currentSpacing - step);
        plexeTraciVehicle->setCACCConstantSpacing(currentSpacing);
        if (currentSpacing != targetSpacing) scheduleAt(simTime() + 0.1, spacingStepMsg);
        return;
    }
    if (msg == leaveTimeoutMsg) {
        // no answer: abort, stay in the platoon (fail-safe)
        LOG << positionHelper->getId() << " leave request timed out, aborting the maneuver\n";
        leaveState = LeaveState::IDLE;
        return;
    }
    if (msg == leaveCheckMsg) {
        if (leaveLane < 0 || traciVehicle->getLaneIndex() == leaveLane) {
            // VERIFY: we are out, tell the old leader
            LeavePlatoonDone* done = new LeavePlatoonDone("LeavePlatoonDone");
            fillManeuverMessage(done, positionHelper->getId(), positionHelper->getExternalId(), oldPlatoonId, oldLeaderId);
            LOG << positionHelper->getId() << " left the platoon lane, sending LeavePlatoonDone\n";
            sendUnicast(done, oldLeaderId, done->getKind());
            // from now on this car is alone
            positionHelper->setPlatoonId(-1);
            positionHelper->setPlatoonFormation({positionHelper->getId()});
            leaveState = LeaveState::DONE;
        }
        else {
            scheduleAt(simTime() + 0.1, leaveCheckMsg);
        }
        return;
    }
    GeneralPlatooningApp::handleSelfMsg(msg);
}

// -------------------------------------------------------------- leave: leader

void GradApp::handleLeaveRequest(const LeavePlatoonRequest* msg)
{
    if (getPlatoonRole() != PlatoonRole::LEADER) return;
    if (msg->getPlatoonId() != positionHelper->getPlatoonId()) return;

    bool permitted = !isInManeuver() && pendingLeaverId == -1 && positionHelper->isInSamePlatoon(msg->getVehicleId()) && msg->getVehicleId() != positionHelper->getId();
    LeavePlatoonResponse* resp = new LeavePlatoonResponse("LeavePlatoonResponse");
    fillManeuverMessage(resp, positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), msg->getVehicleId());
    resp->setPermitted(permitted);
    LOG << positionHelper->getId() << " got LeavePlatoonRequest from " << msg->getVehicleId() << ", permitted: " << permitted << "\n";
    sendUnicast(resp, msg->getVehicleId(), resp->getKind());
    if (permitted) {
        pendingLeaverId = msg->getVehicleId();
        // no joins while somebody is leaving
        setInManeuver(true, nullptr);
    }
}

void GradApp::handleLeaveDone(const LeavePlatoonDone* msg)
{
    if (getPlatoonRole() != PlatoonRole::LEADER) return;
    if (msg->getVehicleId() != pendingLeaverId) return;

    std::vector<int> formation;
    for (int id : positionHelper->getPlatoonFormation())
        if (id != pendingLeaverId) formation.push_back(id);

    // tell SUMO the car is no longer part of this platoon (used for platoon lane changes)
    plexeTraciVehicle->removePlatoonMember(sumoId(pendingLeaverId));
    positionHelper->setPlatoonFormation(formation);

    LOG << positionHelper->getId() << " vehicle " << pendingLeaverId << " left. Sending UpdatePlatoonFormation to all members\n";
    for (unsigned int i = 1; i < formation.size(); i++) {
        UpdatePlatoonFormation* upf = createUpdatePlatoonFormation(positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), formation[i], positionHelper->getPlatoonSpeed(), traciVehicle->getLaneIndex(), formation);
        sendUnicast(upf, formation[i], upf->getKind());
    }
    pendingLeaverId = -1;
    setInManeuver(false, nullptr);
}

} // namespace v2v

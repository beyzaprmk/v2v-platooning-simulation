//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

#include "JoinInMiddle.h"
#include "plexe/apps/GeneralPlatooningApp.h"
#include "messages/OpenGap_m.h"

namespace v2v {

using namespace plexe;

JoinInMiddle::JoinInMiddle(GeneralPlatooningApp* app)
    : JoinAtBack(app)
{
    checkLane = new cMessage("joinInMiddleCheckLane");
}

JoinInMiddle::~JoinInMiddle()
{
    if (checkLane && checkLane->isScheduled()) app->cancelEvent(checkLane);
    delete checkLane;
    checkLane = nullptr;
    delete pendingJoinFormation;
    pendingJoinFormation = nullptr;
}

// ---------------------------------------------------------------- leader side

void JoinInMiddle::handleJoinPlatoonRequest(const JoinPlatoonRequest* msg)
{
    // JoinAtBack::processJoinRequest answers the joiner and builds a new
    // formation with the joiner appended at the back
    if (!processJoinRequest(msg)) return;

    std::vector<int>& f = joinerData->newFormation;
    int oldSize = (int) f.size() - 1;
    int pos = (int) app->par("joinPosition").intValue();

    if (pos >= 1 && pos < oldSize) {
        // move the joiner from the back to index pos
        f.pop_back();
        f.insert(f.begin() + pos, joinerData->joinerId);
        // the car that will be right behind the joiner opens a gap (PREPARE_GAP)
        gapOpenerId = f.at(pos + 1);
        OpenGap* og = new OpenGap("OpenGap");
        app->fillManeuverMessage(og, positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), gapOpenerId);
        og->setSpacing(app->par("gapSpacing").doubleValue());
        LOG << positionHelper->getId() << " asking vehicle " << gapOpenerId << " to open a gap for joiner " << joinerData->joinerId << " at position " << pos << "\n";
        app->sendUnicast(og, gapOpenerId, og->getKind());
        // the cars behind the gap follow the gap opener for a while
        for (size_t i = pos + 2; i < f.size(); i++) {
            OpenGap* follow = new OpenGap("OpenGap");
            app->fillManeuverMessage(follow, positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), f.at(i));
            follow->setKeepSpacing(true);
            follow->setOpenerId(gapOpenerId);
            app->sendUnicast(follow, f.at(i), follow->getKind());
        }
    }
    else {
        gapOpenerId = -1;
    }

    LOG << positionHelper->getId() << " sending MoveToPosition to vehicle with id " << msg->getVehicleId() << "\n";
    MoveToPosition* mtp = createMoveToPosition(positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), joinerData->joinerId, positionHelper->getPlatoonSpeed(), positionHelper->getPlatoonLane(), joinerData->newFormation);
    app->sendUnicast(mtp, joinerData->joinerId, mtp->getKind());
}

void JoinInMiddle::handleMoveToPositionAck(const MoveToPositionAck* msg)
{
    bool waiting = joinManeuverState == JoinManeuverState::L_WAIT_JOINER_IN_POSITION;
    JoinAtBack::handleMoveToPositionAck(msg);
    if (!waiting || joinManeuverState != JoinManeuverState::L_WAIT_JOINER_TO_JOIN) return;
    if (gapOpenerId < 0) return;
    // the joiner is next to the gap and is about to change lane. SUMO only
    // lets it in if the car behind the gap does not "want" the whole gap
    // for itself (for a CACC car SUMO's safe gap is its CACC spacing), so
    // the gap opener goes back to its normal spacing now. Its CACC starts
    // following the joiner as soon as the joiner is in and the formation
    // is updated, a second or so later.
    OpenGap* og = new OpenGap("OpenGap");
    app->fillManeuverMessage(og, positionHelper->getId(), positionHelper->getExternalId(), positionHelper->getPlatoonId(), gapOpenerId);
    og->setSpacing(0);
    app->sendUnicast(og, gapOpenerId, og->getKind());
}

// ---------------------------------------------------------------- joiner side

void JoinInMiddle::handleMoveToPosition(const MoveToPosition* msg)
{
    if (app->getPlatoonRole() != PlatoonRole::JOINER) return;
    if (joinManeuverState != JoinManeuverState::J_WAIT_INFORMATION) return;
    if (msg->getPlatoonId() != targetPlatoonData->platoonId) return;
    if (msg->getVehicleId() != targetPlatoonData->platoonLeader) return;

    targetPlatoonData->from(msg);

    // joining at the back: the original behaviour is fine
    if (targetPlatoonData->joinIndex >= (int) targetPlatoonData->newFormation.size() - 1) {
        joinManeuverState = JoinManeuverState::J_WAIT_INFORMATION;
        JoinAtBack::handleMoveToPosition(msg);
        return;
    }

    // joining in the middle: stay in our own lane and line up behind the
    // car that will be in front of us (newFormation[joinIndex - 1])
    LOG << positionHelper->getId() << " received MoveToPosition. Lining up next to the gap behind vehicle " << targetPlatoonData->frontId() << "\n";
    plexeTraciVehicle->setCACCConstantSpacing(15);
    plexeTraciVehicle->setLeaderVehicleFakeData(0, 0, targetPlatoonData->platoonSpeed);
    plexeTraciVehicle->setFrontVehicleFakeData(0, 0, targetPlatoonData->platoonSpeed, 15);
    plexeTraciVehicle->setCruiseControlDesiredSpeed(targetPlatoonData->platoonSpeed + (30 / 3.6));
    plexeTraciVehicle->setActiveController(FAKED_CACC);
    joinManeuverState = JoinManeuverState::J_MOVE_IN_POSITION;
}

void JoinInMiddle::feedFrontData(const PlatooningBeacon* pb)
{
    if (pb->getVehicleId() == targetPlatoonData->newFormation.at(0)) {
        plexeTraciVehicle->setLeaderVehicleFakeData(pb->getControllerAcceleration(), pb->getAcceleration(), pb->getSpeed());
    }
    if (pb->getVehicleId() == targetPlatoonData->frontId()) {
        Coord frontPosition(pb->getPositionX(), pb->getPositionY(), 0);
        veins::TraCICoord traciPosition = mobility->getManager()->getConnection()->omnet2traci(mobility->getPositionAt(simTime()));
        Coord position(traciPosition.x, traciPosition.y);
        double distance = position.distance(frontPosition) - pb->getLength();
        plexeTraciVehicle->setFrontVehicleFakeData(pb->getControllerAcceleration(), pb->getAcceleration(), pb->getSpeed(), distance);
    }
}

void JoinInMiddle::onPlatoonBeacon(const PlatooningBeacon* pb)
{
    // while approaching, JoinAtBack feeds the faked CACC and sends
    // MoveToPositionAck once we are close behind the front car
    if (joinManeuverState == JoinManeuverState::J_MOVE_IN_POSITION) {
        JoinAtBack::onPlatoonBeacon(pb);
        return;
    }
    // after that, keep feeding the faked CACC until we are in the platoon lane
    if (app->getPlatoonRole() == PlatoonRole::JOINER && targetPlatoonData && (joinManeuverState == JoinManeuverState::J_WAIT_JOIN || changingLane)) {
        feedFrontData(pb);
    }
}

void JoinInMiddle::handleJoinFormation(const JoinFormation* msg)
{
    if (app->getPlatoonRole() != PlatoonRole::JOINER) return;
    if (joinManeuverState != JoinManeuverState::J_WAIT_JOIN) return;
    if (msg->getPlatoonId() != targetPlatoonData->platoonId) return;
    if (msg->getVehicleId() != targetPlatoonData->platoonLeader) return;
    if (changingLane) return;

    if (traciVehicle->getLaneIndex() == targetPlatoonData->platoonLane) {
        JoinAtBack::handleJoinFormation(msg);
        return;
    }

    // EXECUTE: move into the gap. setFixedLane() lets SUMO change lane only
    // when its gap check says it is safe, so we wait for it here. For a car
    // under ACC/CACC that check uses the ACC time headway (1.2 s = 33 m at
    // 100 km/h in front of us), which a 30 m gap can never satisfy. The gap
    // was opened on purpose and measured with V2V beacons, so for the lane
    // change we lower our headway to 0.3 s and put it back once we are in.
    LOG << positionHelper->getId() << " received JoinFormation. Changing lane into the gap\n";
    delete pendingJoinFormation;
    pendingJoinFormation = msg->dup();
    changingLane = true;
    requestLaneChange();
    app->scheduleAt(simTime() + 0.1, checkLane);
}

bool JoinInMiddle::handleSelfMsg(cMessage* msg)
{
    if (msg != checkLane) return false;
    if (traciVehicle->getLaneIndex() == targetPlatoonData->platoonLane) {
        LOG << positionHelper->getId() << " is now in the platoon lane, switching to CACC\n";
        changingLane = false;
        plexeTraciVehicle->setACCHeadwayTime(app->getHeadway(ACC));
        JoinAtBack::handleJoinFormation(pendingJoinFormation);
        delete pendingJoinFormation;
        pendingJoinFormation = nullptr;
    }
    else {
        app->scheduleAt(simTime() + 0.1, checkLane);
    }
    return true;
}

void JoinInMiddle::requestLaneChange()
{
    plexeTraciVehicle->setACCHeadwayTime(0.3);
    plexeTraciVehicle->setFixedLane(targetPlatoonData->platoonLane);
}

} // namespace v2v

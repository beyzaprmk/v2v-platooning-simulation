//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

#include "GradScenario.h"

namespace v2v {

using namespace plexe;

Define_Module(GradScenario);

void GradScenario::initialize(int stage)
{
    ManeuverScenario::initialize(stage);
    if (stage == 2) {
        gradApp = dynamic_cast<GradApp*>(app);
        if (!gradApp) throw cRuntimeError("GradScenario needs appl_type = \"v2v.grad.GradApp\"");
        leaderSpeed = par("leaderSpeed").doubleValue() / 3.6;
        setupCar();
    }
}

cMessage* GradScenario::scheduleAction(const char* name, simtime_t at)
{
    cMessage* m = new cMessage(name);
    scheduleAt(std::max(at, simTime()), m);
    return m;
}

void GradScenario::setupCar()
{
    int id = positionHelper->getId();
    int lane = traciVehicle->getLaneIndex();
    bool inPlatoon = positionHelper->getPlatoonId() >= 0;

    if (!inPlatoon) {
        // a free car (for example the one that will join): radar ACC
        plexeTraciVehicle->setCruiseControlDesiredSpeed(leaderSpeed);
        plexeTraciVehicle->setActiveController(ACC);
        plexeTraciVehicle->setFixedLane(lane);
        app->setPlatoonRole(PlatoonRole::NONE);
    }
    else if (positionHelper->isLeader()) {
        plexeTraciVehicle->setCruiseControlDesiredSpeed(leaderSpeed);
        plexeTraciVehicle->setActiveController(positionHelper->getController());
        plexeTraciVehicle->setFixedLane(lane);
        positionHelper->setPlatoonLane(lane);
        app->setPlatoonRole(PlatoonRole::LEADER);
    }
    else {
        // followers: CACC. The cruise speed is only an upper bound.
        plexeTraciVehicle->setCruiseControlDesiredSpeed(leaderSpeed + 30 / 3.6);
        plexeTraciVehicle->setActiveController(positionHelper->getController());
        plexeTraciVehicle->setFixedLane(lane);
        app->setPlatoonRole(PlatoonRole::FOLLOWER);
    }

    // araya girme / join at back
    if (id == par("joinerId").intValue()) joinMsg = scheduleAction("join", par("joinAt").doubleValue());
    // aradan cikma / cikma
    if (id == par("leaveId").intValue()) leaveMsg = scheduleAction("leave", par("leaveAt").doubleValue());
    // merge of two platoons (this car is the leader of the platoon behind)
    if (id == par("mergeLeaderId").intValue()) mergeMsg = scheduleAction("merge", par("mergeAt").doubleValue());

    bool firstPlatoon = positionHelper->getPlatoonId() == 0;
    // joint lane change of the whole platoon, done by its leader
    if (firstPlatoon && positionHelper->isLeader() && par("platoonLaneChangeAt").doubleValue() >= 0)
        laneChangeMsg = scheduleAction("platoonLaneChange", par("platoonLaneChangeAt").doubleValue());
    // the whole platoon takes the exit (every member re-routes at the agreed time)
    if (firstPlatoon && par("platoonExitAt").doubleValue() >= 0)
        exitMsg = scheduleAction("platoonExit", par("platoonExitAt").doubleValue());
    // leader emergency braking
    if (firstPlatoon && positionHelper->isLeader() && par("leaderBrakeAt").doubleValue() >= 0)
        brakeMsg = scheduleAction("leaderBrake", par("leaderBrakeAt").doubleValue());
}

void GradScenario::handleSelfMsg(cMessage* msg)
{
    ManeuverScenario::handleSelfMsg(msg);

    if (msg == joinMsg) {
        LOG << positionHelper->getId() << " starting join maneuver\n";
        gradApp->startJoinManeuver(0, 0, -1);
    }
    else if (msg == leaveMsg) {
        LOG << positionHelper->getId() << " starting leave maneuver\n";
        gradApp->startLeaveManeuver(par("leaveLane").intValue(), par("leaveExitEdge").stdstringValue());
    }
    else if (msg == mergeMsg) {
        LOG << positionHelper->getId() << " starting merge maneuver\n";
        app->startMergeManeuver(0, 0, -1);
    }
    else if (msg == laneChangeMsg) {
        int to = par("platoonLaneChangeTo").intValue();
        LOG << positionHelper->getId() << " platoon lane change to lane " << to << "\n";
        // SUMO moves the leader and all registered members together, when it is safe
        plexeTraciVehicle->performPlatoonLaneChange(to);
        positionHelper->setPlatoonLane(to);
    }
    else if (msg == exitMsg) {
        LOG << positionHelper->getId() << " re-routing to " << par("platoonExitEdge").stdstringValue() << "\n";
        traciVehicle->changeTarget(par("platoonExitEdge").stdstringValue());
    }
    else if (msg == brakeMsg) {
        double decel = par("leaderBrakeDeceleration").doubleValue();
        LOG << positionHelper->getId() << " emergency braking at " << decel << " m/s^2\n";
        plexeTraciVehicle->setFixedAcceleration(1, -decel);
    }
}

GradScenario::~GradScenario()
{
    for (cMessage** m : {&joinMsg, &leaveMsg, &mergeMsg, &laneChangeMsg, &exitMsg, &brakeMsg}) {
        cancelAndDelete(*m);
        *m = nullptr;
    }
}

} // namespace v2v

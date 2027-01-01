//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//
// One scenario module for all the demo maneuvers. Every action is switched
// on from omnetpp.ini by giving it a vehicle id and/or a time (see GradScenario.ned).
//

#pragma once

#include "plexe/scenarios/ManeuverScenario.h"
#include "GradApp.h"

namespace v2v {

using namespace plexe;

class GradScenario : public ManeuverScenario {

public:
    GradScenario() {}
    virtual ~GradScenario();
    virtual void initialize(int stage) override;

protected:
    virtual void handleSelfMsg(cMessage* msg) override;
    void setupCar();
    cMessage* scheduleAction(const char* name, simtime_t at);

    GradApp* gradApp = nullptr;
    double leaderSpeed = 0; // m/s

    cMessage* joinMsg = nullptr;
    cMessage* leaveMsg = nullptr;
    cMessage* mergeMsg = nullptr;
    cMessage* laneChangeMsg = nullptr;
    cMessage* exitMsg = nullptr;
    cMessage* brakeMsg = nullptr;
};

} // namespace v2v

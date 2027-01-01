//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//
// Inserts nCars Plexe cars as platoons of platoonSize on one lane of a named
// route, and optionally one extra (free) car later, e.g. a car that will join.
//

#pragma once

#include "plexe/mobility/TraCIBaseTrafficManager.h"

namespace v2v {

using namespace plexe;

class GradTrafficManager : public TraCIBaseTrafficManager {

public:
    virtual void initialize(int stage) override;
    virtual ~GradTrafficManager();

protected:
    virtual void handleSelfMsg(cMessage* msg) override;
    virtual void scenarioLoaded() override;
    void insertPlatoons();
    void insertExtraCar();

    cMessage* insertPlatoonMessage = nullptr;
    cMessage* insertExtraMessage = nullptr;

    int nCars, platoonSize, platoonLane;
    std::string platoonRoute, platooningVType;
    double platoonInsertSpeed, platoonInsertDistance, platoonInsertHeadway, platoonLeaderHeadway, platoonAdditionalDistance, platoonInsertPosition;

    bool extraCar;
    int extraCarLane;
    double extraCarPosition, extraCarSpeed;
    std::string extraCarRoute;

    struct Vehicle automated;
};

} // namespace v2v

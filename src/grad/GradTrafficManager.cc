//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

#include "GradTrafficManager.h"

namespace v2v {

using namespace plexe;

Define_Module(GradTrafficManager);

void GradTrafficManager::initialize(int stage)
{
    TraCIBaseTrafficManager::initialize(stage);

    if (stage == 0) {
        nCars = par("nCars");
        platoonSize = par("platoonSize");
        platoonLane = par("platoonLane");
        platoonRoute = par("platoonRoute").stdstringValue();
        platooningVType = par("platooningVType").stdstringValue();
        platoonInsertSpeed = par("platoonInsertSpeed").doubleValue() / 3.6;
        platoonInsertDistance = par("platoonInsertDistance").doubleValue();
        platoonInsertHeadway = par("platoonInsertHeadway").doubleValue();
        platoonLeaderHeadway = par("platoonLeaderHeadway").doubleValue();
        platoonAdditionalDistance = par("platoonAdditionalDistance").doubleValue();
        platoonInsertPosition = par("platoonInsertPosition").doubleValue();

        extraCar = par("extraCar").boolValue();
        extraCarLane = par("extraCarLane");
        extraCarPosition = par("extraCarPosition").doubleValue();
        extraCarSpeed = par("extraCarSpeed").doubleValue() / 3.6;
        extraCarRoute = par("extraCarRoute").stdstringValue();

        insertPlatoonMessage = new cMessage("insertPlatoons");
        scheduleAt(SimTime(par("platoonInsertTime").doubleValue()), insertPlatoonMessage);
        if (extraCar) {
            insertExtraMessage = new cMessage("insertExtraCar");
            scheduleAt(SimTime(par("extraCarInsertTime").doubleValue()), insertExtraMessage);
        }
    }
}

void GradTrafficManager::scenarioLoaded()
{
    automated.id = findVehicleTypeIndex(platooningVType);
    automated.lane = platoonLane;
    automated.position = 0;
    automated.speed = platoonInsertSpeed;
}

void GradTrafficManager::handleSelfMsg(cMessage* msg)
{
    TraCIBaseTrafficManager::handleSelfMsg(msg);
    if (msg == insertPlatoonMessage) insertPlatoons();
    if (msg == insertExtraMessage) insertExtraCar();
}

void GradTrafficManager::insertPlatoons()
{
    // same layout as Plexe's PlatoonsTrafficManager, but on one chosen lane and route
    double distance = platoonInsertSpeed * platoonInsertHeadway + platoonInsertDistance;
    int nPlatoons = nCars / platoonSize;
    double platoonLength = platoonSize * 4 + (platoonSize - 1) * distance;
    double platoonDistance = platoonInsertSpeed * platoonLeaderHeadway + platoonAdditionalDistance;
    double totalLength = nPlatoons * platoonLength + (nPlatoons - 1) * platoonDistance;

    double roadPosition = platoonInsertPosition + totalLength;
    int position = 0;
    int platoonId = 0;
    for (int id = 0; id < nCars; id++) {
        VehicleInfo info;
        info.controller = position == 0 ? ACC : controller;
        info.id = id;
        info.position = position;
        info.platoonId = platoonId;
        info.distance = position == 0 ? 2 : platoonInsertDistance;
        info.headway = position == 0 ? platoonLeaderHeadway : platoonInsertHeadway;

        automated.position = roadPosition;
        automated.lane = platoonLane;
        addVehicleToQueue(platoonRoute, automated);
        positions.addVehicleToPlatoon(id, info);
        if (position == 0) {
            PlatoonInfo pinfo;
            pinfo.speed = platoonInsertSpeed;
            pinfo.lane = platoonLane;
            positions.setPlatoonInformation(platoonId, pinfo);
        }

        position++;
        if (position == platoonSize) {
            position = 0;
            platoonId++;
            roadPosition -= (platoonDistance + 4);
        }
        else {
            roadPosition -= (4 + distance);
        }
    }
}

void GradTrafficManager::insertExtraCar()
{
    // a car that is not in any platoon (id = nCars)
    struct Vehicle v = automated;
    v.lane = extraCarLane;
    v.position = extraCarPosition;
    v.speed = extraCarSpeed;
    addVehicleToQueue(extraCarRoute, v);

    VehicleInfo info;
    info.id = nCars;
    info.platoonId = -1;
    info.position = -1;
    info.controller = ACC;
    info.distance = 2;
    info.headway = 1.2;
    positions.vehicleInfo[nCars] = info;
}

GradTrafficManager::~GradTrafficManager()
{
    cancelAndDelete(insertPlatoonMessage);
    insertPlatoonMessage = nullptr;
    cancelAndDelete(insertExtraMessage);
    insertExtraMessage = nullptr;
}

} // namespace v2v

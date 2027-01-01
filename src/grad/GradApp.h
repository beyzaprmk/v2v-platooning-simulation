//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//
// GradApp = Plexe's GeneralPlatooningApp (join / merge maneuvers) plus:
//  1. the CACC of every follower is fed with the leader's and the front car's
//     V2V beacons (like SimplePlatooningApp does), so the controller really
//     uses received data. Counters of received beacons are recorded as scalars.
//  2. a message-based LEAVE maneuver ("aradan cikma" / "cikma"):
//       follower -> leader  LeavePlatoonRequest        (REQUEST)
//       leader -> follower  LeavePlatoonResponse       (ACK or NACK)
//       follower switches to radar ACC and changes lane (EXECUTE)
//       follower -> leader  LeavePlatoonDone           (VERIFY)
//       leader -> all       UpdatePlatoonFormation; the car behind closes the gap
//     If no answer comes within leaveTimeout, the follower aborts and stays.
//  3. OpenGap handling, used by the JoinInMiddle maneuver ("araya girme").
//

#pragma once

#include "plexe/apps/GeneralPlatooningApp.h"
#include "JoinInMiddle.h"
#include "messages/LeavePlatoonRequest_m.h"
#include "messages/LeavePlatoonResponse_m.h"
#include "messages/LeavePlatoonDone_m.h"
#include "messages/OpenGap_m.h"

namespace v2v {

using namespace plexe;

class GradApp : public GeneralPlatooningApp {

public:
    GradApp() {}
    virtual ~GradApp();

    /**
     * Ask the leader to let this car leave the platoon.
     * @param leaveLane lane to move to once the leader agrees
     * @param exitEdge if not empty, the car also re-routes to this edge (e.g. "offramp")
     */
    void startLeaveManeuver(int leaveLane, const std::string& exitEdge);

    /**
     * Same as GeneralPlatooningApp::startJoinManeuver, but uses JoinInMiddle
     * when the parameter joinPosition is >= 1. Plexe keeps its own join
     * maneuver private, so JoinInMiddle is owned and driven by this class.
     */
    void startJoinManeuver(int platoonId, int leaderId, int position);

    virtual void handleUpdatePlatoonFormation(const UpdatePlatoonFormation* msg) override;

protected:
    virtual void initialize(int stage) override;
    virtual void finish() override;
    virtual void handleSelfMsg(cMessage* msg) override;
    virtual void onPlatoonBeacon(const PlatooningBeacon* pb) override;
    virtual void onManeuverMessage(ManeuverMessage* mm) override;
    virtual void logVehicleData(bool crashed) override;

    void feedCacc(const PlatooningBeacon* pb);
    void handleOpenGap(const OpenGap* msg);
    void handleLeaveRequest(const LeavePlatoonRequest* msg);
    void handleLeaveResponse(const LeavePlatoonResponse* msg);
    void handleLeaveDone(const LeavePlatoonDone* msg);
    std::string sumoId(int vehicleId) const;

    // join in the middle; nullptr = use Plexe's JoinAtBack
    JoinInMiddle* middleJoin = nullptr;

    // parameters
    bool feedCaccFromBeacons = true;
    simtime_t leaveTimeout;
    double leaveHeadway = 1.2;

    // statistics
    long beaconsFromLeader = 0;
    long beaconsFromFront = 0;
    long beaconsTotal = 0;
    cOutVector beaconsFromFrontOut;

    // gap opening (JoinInMiddle)
    double normalSpacing = -1;
    bool gapOpened = false;
    double gapOpenRate = 2;       // m/s, how fast the spacing grows
    double currentSpacing = -1;
    double targetSpacing = -1;
    cMessage* spacingStepMsg = nullptr;
    // while a gap opens in front of us: whose data we use as "leader"
    int virtualLeaderId = -1;

    // leave maneuver, follower side
    enum class LeaveState { IDLE, WAIT_REPLY, CHANGING_LANE, DONE };
    LeaveState leaveState = LeaveState::IDLE;
    int leaveLane = -1;
    std::string leaveExitEdge;
    int oldLeaderId = -1;
    int oldPlatoonId = -1;
    cMessage* leaveTimeoutMsg = nullptr;
    cMessage* leaveCheckMsg = nullptr;

    // leave maneuver, leader side
    int pendingLeaverId = -1;
};

} // namespace v2v

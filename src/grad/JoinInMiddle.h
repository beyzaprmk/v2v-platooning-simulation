//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//
// "Araya girme": a car joins the platoon in the middle instead of at the back.
//
// Message sequence (same messages as JoinAtBack, plus OpenGap):
//   joiner -> leader  JoinPlatoonRequest                                       [REQUEST]
//   leader -> joiner  JoinPlatoonResponse (permitted)
//   leader -> car that will be behind the joiner  OpenGap(spacing = gapSpacing)
//             that car grows its CACC spacing slowly (gapOpenRate)          [PREPARE_GAP]
//   leader -> every car behind it  OpenGap(keepSpacing, openerId): they take
//             their CACC "leader" data from the gap opener meanwhile
//   leader -> joiner  MoveToPosition (new formation with the joiner inside)
//   joiner drives in the next lane until it is next to the gap, then
//   joiner -> leader  MoveToPositionAck
//   leader -> joiner  JoinFormation
//   leader -> gap opener  OpenGap(spacing = 0): back to normal spacing, so
//             SUMO's lane change check lets the joiner in
//   joiner changes lane into the gap (0.3 s ACC headway while doing it)     [EXECUTE]
//   joiner -> leader  JoinFormationAck
//   leader -> all     UpdatePlatoonFormation; everyone follows the new order  [VERIFY]
//
// The insertion index comes from the app parameter joinPosition (1 = right
// behind the leader). If it is >= the platoon size the car joins at the back.
//

#pragma once

#include "plexe/maneuver/JoinAtBack.h"

namespace v2v {

using namespace plexe;

class JoinInMiddle : public JoinAtBack {

public:
    JoinInMiddle(GeneralPlatooningApp* app);
    virtual ~JoinInMiddle();

    virtual void onPlatoonBeacon(const PlatooningBeacon* pb) override;
    virtual void handleJoinPlatoonRequest(const JoinPlatoonRequest* msg) override;
    virtual void handleMoveToPosition(const MoveToPosition* msg) override;
    virtual void handleJoinFormation(const JoinFormation* msg) override;
    virtual bool handleSelfMsg(cMessage* msg) override;
    virtual void handleMoveToPositionAck(const MoveToPositionAck* msg) override;

protected:
    // joiner side: we got JoinFormation and are changing lane into the gap
    bool changingLane = false;
    // copy of the JoinFormation we got, replayed to JoinAtBack once we are in the lane
    JoinFormation* pendingJoinFormation = nullptr;
    // periodic check of the lane change
    cMessage* checkLane = nullptr;
    // leader side: which car was asked to open a gap
    int gapOpenerId = -1;

    void feedFrontData(const PlatooningBeacon* pb);
    void requestLaneChange();
};

} // namespace v2v

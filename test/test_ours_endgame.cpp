#include <gtest/gtest.h>
#include <action_msgs/msg/goal_status.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <limits>
#include <random>
#include "frontier_exploration_ros2/frontier_explorer_core.hpp"
namespace frontier_exploration_ros2 { namespace {
class Handle : public GoalHandleInterface {
 void cancel_goal_async(std::function<void(bool,const std::string &)> cb) override {cb(true, "accepted");}
};
struct Fixture {
 int64_t now{1000000000LL}; int decisions{0}, stops{0}, natural{0}, returned{0};
 geometry_msgs::msg::Pose pose; nav_msgs::msg::OccupancyGrid grid, costs;
 FrontierSequence candidates; std::vector<GoalDispatchRequest> dispatches;
 std::vector<FrontierDecisionBatchObservation> batches;
 std::vector<std::string> evaluations;
 std::vector<std::string> progress_resets;
 std::vector<std::string> progress_observations;
 std::unique_ptr<FrontierExplorerCore> core;
 Fixture(std::string mode="active", std::string strategy="two_stage_ours", std::string decision="tag_ch2_refinement") {
  pose.position.x=1; pose.position.y=1; pose.orientation.w=1;
  grid.header.frame_id="map"; grid.header.stamp.sec=1;
  grid.info.width=160; grid.info.height=100; grid.info.resolution=0.1;
  grid.info.origin.orientation.w=1; grid.data.assign(16000,0); grid.data[50*160+120]=-1;
  costs=grid; costs.data.assign(16000,0);
  FrontierLike f{{12.05,5.05},{11.95,5.05},1};
  f.center_cell={120,50}; f.start_cell={120,50};
  f.visible_reveal_bounds=FrontierLike::CellBounds{119,49,121,51}; candidates={f};
  FrontierExplorerCoreParams p; p.ours_endgame_policy_mode=mode; p.tag_ch2_selection_strategy=strategy;
  p.tag_ch2_decision_mode=decision; p.frontier_map_optimization_enabled=false;
  p.frontier_selection_min_distance=0; p.post_goal_settle_enabled=false;
  p.tag_ch2_candidate_export_enabled=true; p.tag_ch2_candidate_export_session_id="endgame-test";
  FrontierExplorerCoreCallbacks cb; cb.now_ns=[this](){return now;};
  cb.get_current_pose=[this](){return std::optional<geometry_msgs::msg::Pose>(pose);};
  cb.get_current_pose_metadata=[this](){return std::optional<FrontierRobotPoseMetadata>(
    FrontierRobotPoseMetadata{"map",now,"synthetic timestamped TF input"});};
  cb.publish_candidate_batch=[this](const FrontierDecisionBatchObservation & b){batches.push_back(b);};
  cb.request_tag_ch2_decision=[this](uint64_t,const auto &,const auto & seq){
    ++decisions; EXPECT_EQ(seq.size(),candidates.size());
    EXPECT_EQ(seq.front().goal_point,candidates.front().goal_point); return true;};
  cb.frontier_search=[this](const auto &,const auto &,const auto &,const auto &,double,bool){
    FrontierSearchResult r; r.frontiers=candidates; return r;};
  cb.on_ours_satisficing_stop=[this](){++stops;}; cb.on_exploration_complete=[this](){++natural;};
  cb.on_return_to_start_succeeded=[this](int){++returned;};
  cb.on_endgame_evaluation=[this](const std::string & v){evaluations.push_back(v);};
  cb.on_endgame_progress_reset=[this](const std::string & v,const auto & msg){
   EXPECT_GT(msg.info.width,0U); progress_resets.push_back(v);};
  cb.on_endgame_progress_observation=[this](const std::string & v){progress_observations.push_back(v);};
  cb.dispatch_goal_request=[this](const GoalDispatchRequest & r){dispatches.push_back(r);};
  core=std::make_unique<FrontierExplorerCore>(p,cb);
  geometry_msgs::msg::PoseStamped start; start.header.frame_id="map"; start.pose=pose; core->start_pose=start;
 }
 void history(int samples=34, bool move=true) {
  for(int i=1;i<=samples;++i) {
   now=int64_t(i)*1000000000LL; grid.header.stamp.sec=i; costs.header.stamp.sec=i;
   if(move) {pose.position.y=1+0.25*(i-1);}
   core->ingestRawMapUpdate(OccupancyGrid2d(grid));
  }
  core->costmap=OccupancyGrid2d(costs); core->refresh_decision_map();
 }
 void run() {core->try_send_next_goal();}
 void expect_condition(const std::string & key, bool b) {
  ASSERT_FALSE(evaluations.empty()); EXPECT_NE(evaluations.back().find("\""+key+"\":"+(b?"true":"false")), std::string::npos) << evaluations.back();
 }
 void accept_return() {ASSERT_EQ(dispatches.size(),1U); EXPECT_EQ(dispatches[0].goal_kind,"return_to_start");
  core->goal_response_callback(core->current_dispatch_id,std::make_shared<Handle>(),true,"");}
};
TEST(OursEndgame,T1OffPreservesSelection) {Fixture f("off"); f.history(); f.run(); EXPECT_EQ(f.decisions,1); EXPECT_EQ(f.stops,0); EXPECT_TRUE(f.evaluations.empty());}
TEST(OursEndgame,T2ShadowOnlyObserves) {Fixture f("shadow"); f.history(); f.run(); f.expect_condition("eligible",true); EXPECT_EQ(f.decisions,1); EXPECT_EQ(f.stops,0); EXPECT_TRUE(f.dispatches.empty());}
TEST(OursEndgame,T3LowGainStopsBeforeSelection) {Fixture f; f.history(); f.run(); f.expect_condition("eligible",true); EXPECT_EQ(f.stops,1); EXPECT_EQ(f.natural,0); EXPECT_EQ(f.decisions,0); ASSERT_EQ(f.dispatches.size(),1U); EXPECT_EQ(f.dispatches[0].goal_kind,"return_to_start");
 ASSERT_EQ(f.batches.size(),1U); EXPECT_EQ(f.batches[0].batch_id,1U); EXPECT_EQ(f.batches[0].session_id,"endgame-test");
 ASSERT_EQ(f.batches[0].candidates.size(),1U); EXPECT_EQ(f.batches[0].candidates[0].candidate.goal_point,f.candidates[0].goal_point);
 EXPECT_NE(f.evaluations[0].find("\"candidate_batch_id\":1"),std::string::npos); }
TEST(OursEndgame,T4SmallDoorLargeUnknownRoom) {Fixture f; for(int y=45;y<85;++y) {for(int x=120;x<150;++x) {f.grid.data[y*160+x]=-1;}} f.history(); f.run(); f.expect_condition("A",true); f.expect_condition("B",true); f.expect_condition("C",true); f.expect_condition("D",true); f.expect_condition("E",false); EXPECT_EQ(f.decisions,1); EXPECT_EQ(f.stops,0); EXPECT_NE(f.evaluations.back().find("LARGE_UNKNOWN_COMPONENT"),std::string::npos);}
TEST(OursEndgame,T5InsufficientHistoryOrMotionContinues) {for(bool move:{true,false}) {Fixture f; f.history(move?2:34,move); f.run(); f.expect_condition("D",false); EXPECT_EQ(f.stops,0); EXPECT_EQ(f.decisions,1); EXPECT_NE(f.evaluations.back().find("ENDGAME_EVIDENCE_INSUFFICIENT"),std::string::npos);}}
TEST(OursEndgame,MissingOrStalePoseMetadataCannotGrantProgress) {
 for(bool missing:{true,false}) {Fixture f;
  f.core->callbacks.get_current_pose_metadata=[missing](){return missing ?
    std::optional<FrontierRobotPoseMetadata>{} : std::optional<FrontierRobotPoseMetadata>(
      FrontierRobotPoseMetadata{"map",1,"old transform"});};
  f.history(); f.run(); f.expect_condition("D",false); EXPECT_EQ(f.stops,0); EXPECT_EQ(f.decisions,1);
 }
}
TEST(OursEndgame,T6ManyOrHighGainContinues) {for(bool many:{true,false}) {Fixture f; if(many) {f.candidates.push_back(f.candidates[0]);f.candidates.push_back(f.candidates[0]);} else {for(int y=48;y<53;++y) {for(int x=120;x<124;++x) {f.grid.data[y*160+x]=-1;}} f.candidates[0].visible_reveal_bounds=FrontierLike::CellBounds{119,47,124,53};} f.history(); f.run(); f.expect_condition(many?"A":"B",false); EXPECT_EQ(f.stops,0); EXPECT_EQ(f.decisions,1);}}
TEST(OursEndgame,T7HeuristicActiveRejected) {EXPECT_THROW(Fixture("active","heuristic_dp"),std::invalid_argument); Fixture f("off","heuristic_dp"); f.history(); f.run(); EXPECT_EQ(f.decisions,1); EXPECT_EQ(f.stops,0);}
TEST(OursEndgame,T8OriginalActiveRejectedAndOffUnchanged) {EXPECT_THROW(Fixture("active","two_stage_ours","original_mrtsp"),std::invalid_argument); Fixture f("off","two_stage_ours","original_mrtsp"); f.history(); f.run(); EXPECT_EQ(f.stops,0); ASSERT_EQ(f.dispatches.size(),1U); EXPECT_EQ(f.dispatches[0].goal_kind,"frontier");}
TEST(OursEndgame,T9ActiveCancelAndUntrustedHandleBlockReturn) {for(int state=0;state<4;++state) {Fixture f; f.history(); if(state==0) {
 geometry_msgs::msg::PoseStamped goal; goal.header.frame_id="map"; goal.pose=f.pose; goal.pose.position.x=6;
 ASSERT_TRUE(f.core->send_pose_goal(goal,"frontier",std::nullopt,{},"external transport test"));
 f.core->goal_response_callback(f.core->current_dispatch_id,std::make_shared<Handle>(),true,"");
 ASSERT_TRUE(f.core->goal_in_progress); f.dispatches.clear();
} if(state==1) {f.core->cancel_request_in_progress=true;} if(state==2) {f.core->goal_handle=std::make_shared<Handle>();} if(state==3) {f.core->set_tag_ch2_recovery_waiting(true);} f.run(); EXPECT_EQ(f.stops,0); EXPECT_TRUE(f.dispatches.empty());}}
TEST(OursEndgame,UnknownActionResultBlocksSatisficingEvenAfterCoreClearsHandle) {
 Fixture f; f.history(); geometry_msgs::msg::PoseStamped goal; goal.header.frame_id="map"; goal.pose=f.pose;
 ASSERT_TRUE(f.core->send_pose_goal(goal,"tag_ch2_refinement",std::nullopt,{},"transport input"));
 f.core->goal_response_callback(f.core->current_dispatch_id,std::make_shared<Handle>(),true,"");
 f.core->get_result_callback(f.core->current_dispatch_id,0,0,"","result future unavailable");
 f.run(); EXPECT_EQ(f.stops,0); EXPECT_EQ(f.dispatches.size(),1U);
 EXPECT_TRUE(f.core->ours_endgame_action_uncertain_);
}
TEST(OursEndgame,T10IndependentStopReturnSuccessAndIdle) {Fixture f; f.history(); f.run(); f.accept_return(); f.run(); EXPECT_EQ(f.dispatches.size(),1U); f.core->get_result_callback(f.core->current_dispatch_id,4,0,""); EXPECT_EQ(f.returned,1); EXPECT_TRUE(f.core->return_to_start_completed); f.run(); EXPECT_EQ(f.stops,1); EXPECT_EQ(f.natural,0); f.core->stop_exploration_session("control_stop"); EXPECT_TRUE(f.core->ready_for_shutdown()); EXPECT_EQ(f.core->goal_state,GoalLifecycleState::IDLE);}
TEST(OursEndgame,T11FailedReturnCannotPublishSuccess) {Fixture f; f.history(); f.run(); f.accept_return(); f.core->get_result_callback(f.core->current_dispatch_id,6,1,"aborted"); EXPECT_EQ(f.returned,0); EXPECT_FALSE(f.core->return_to_start_completed); EXPECT_EQ(f.natural,0); f.core->stop_exploration_session("control_stop"); if(f.core->goal_in_progress) {f.core->get_result_callback(f.core->current_dispatch_id,5,0,"");} EXPECT_TRUE(f.core->ready_for_shutdown());}
TEST(OursEndgame,T12NaturalExhaustionUnchanged) {Fixture f; f.candidates.clear(); f.history(); f.run(); EXPECT_EQ(f.natural,1); EXPECT_EQ(f.stops,0); EXPECT_EQ(f.decisions,0); EXPECT_TRUE(f.evaluations.empty()); ASSERT_EQ(f.dispatches.size(),1U); EXPECT_EQ(f.dispatches[0].goal_kind,"return_to_start");}
TEST(OursEndgame,UnknownBorderAndMissingBoundsProtected) {for(bool border:{true,false}) {Fixture f; if(border) {for(int x=120;x<160;++x) {f.grid.data[50*160+x]=-1;}} else {f.candidates[0].visible_reveal_bounds.reset();} f.history(); f.run(); f.expect_condition("E",false); EXPECT_EQ(f.stops,0);}}
TEST(OursEndgame,GeometryClockAndMapExpansion) {
 for(int mode=0;mode<5;++mode) {Fixture f; f.history(); f.now+=1000000000LL; f.grid.header.stamp.sec=35;
  if(mode==0) {f.grid.info.origin.position.x=0.05;}
  if(mode==1) {f.grid.header.stamp.sec=1;}
  if(mode==2) {f.grid.info.resolution=0.2;}
  if(mode==3) {f.grid.header.frame_id="untrusted";}
  if(mode==4) {f.grid.data[5]=-1;}
  f.core->ingestRawMapUpdate(OccupancyGrid2d(f.grid)); f.run(); f.expect_condition("D",false); EXPECT_EQ(f.stops,0);
 }
 Fixture f; f.history(); auto expanded=f.grid; expanded.info.width=170; expanded.data.assign(17000,-1);
 for(int y=0;y<100;++y) {for(int x=0;x<160;++x) {expanded.data[y*170+x]=f.grid.data[y*160+x];}}
 expanded.header.stamp.sec=35; f.now=35000000000LL; f.pose.position.y+=0.25;
 f.core->ingestRawMapUpdate(OccupancyGrid2d(expanded)); f.run(); f.expect_condition("D",true);
}
TEST(OursEndgame,ContinuousMapProgressAndReasonedResets) {
 Fixture continuous("shadow"); continuous.history(); continuous.run();
 continuous.expect_condition("D",true);
 Fixture f("shadow"); f.history();
 EXPECT_TRUE(f.progress_resets.empty());
 f.now+=1000000000LL; f.grid.header.stamp.sec=35;
 f.grid.info.origin.position.x=0.05;
 f.core->ingestRawMapUpdate(OccupancyGrid2d(f.grid));
 EXPECT_TRUE(f.progress_resets.empty());
 ASSERT_EQ(f.progress_observations.size(),34U);
 EXPECT_NE(f.progress_observations.back().find("\"map_generation\":35"),std::string::npos);
 EXPECT_NE(f.progress_observations.back().find("\"origin_delta_cells_x\":"),std::string::npos);
 f.run(); f.expect_condition("D",false); // boundary movement is charged as progress
}
TEST(OursEndgame,ProgressResetReasonCounterexamples) {
 const std::vector<std::string> reasons={"MAP_MESSAGE_GAP","MAP_STAMP_NON_MONOTONIC",
  "MAP_RESOLUTION_CHANGED","KNOWN_CELL_REVERTED_TO_UNKNOWN",
  "POSE_MOTION_DISCONTINUITY","TF_MISSING_STALE_OR_WRONG_FRAME"};
 for(size_t case_id=0;case_id<reasons.size();++case_id) {
  Fixture f("shadow"); f.history(); f.now=35000000000LL; f.grid.header.stamp.sec=35;
  if(case_id==0) {f.now=41000000000LL; f.grid.header.stamp.sec=41;}
  if(case_id==1) {f.now=34000000000LL; f.grid.header.stamp.sec=34;}
  if(case_id==2) {f.grid.info.resolution=0.2;}
  if(case_id==3) {f.grid.data[5]=-1;}
  if(case_id==4) {f.pose.position.y+=20;}
  if(case_id==5) {f.core->callbacks.get_current_pose_metadata=[](){return
    std::optional<FrontierRobotPoseMetadata>{};};}
  f.core->ingestRawMapUpdate(OccupancyGrid2d(f.grid));
  ASSERT_EQ(f.progress_resets.size(),1U) << case_id;
  EXPECT_NE(f.progress_resets[0].find(reasons[case_id]),std::string::npos) << f.progress_resets[0];
 }
}
TEST(OursEndgame,UnknownGoalUsesOnlySafeNearbyObservation) {
 Fixture f("shadow"); f.grid.data[50*160+119]=-1; f.costs.data[50*160+119]=-1;
 f.history(); f.run();
 ASSERT_EQ(f.evaluations.size(),1U);
 EXPECT_NE(f.evaluations[0].find("\"global_endpoint_cost\":-1"),std::string::npos);
 EXPECT_NE(f.evaluations[0].find("ALTERNATE_KNOWN_FREE_OBSERVATION_ESTIMATE"),std::string::npos);
 EXPECT_NE(f.evaluations[0].find("\"gain_observation_x\":"),std::string::npos);
 EXPECT_EQ(f.evaluations[0].find("\"predicted_visible_reveal_m\":null"),std::string::npos);
 EXPECT_EQ(f.stops,0);
}
TEST(OursEndgame,UnknownOrBlockedObservationCannotGrantGain) {
 for(int cost:{-1,100}) {
  Fixture f("shadow"); f.grid.data[50*160+119]=-1;
  for(int y=49;y<=51;++y) {for(int x=119;x<=121;++x) {f.costs.data[y*160+x]=cost;}}
  f.history(); f.run(); ASSERT_EQ(f.evaluations.size(),1U);
  EXPECT_NE(f.evaluations[0].find("\"predicted_visible_reveal_m\":null"),std::string::npos);
  f.expect_condition("B",false); EXPECT_EQ(f.stops,0);
 }
}

// Independent area oracle: partition the two grids by every world-space cell
// boundary, then integrate points in each open rectangle. This does not use
// the production cell-intersection loop or aligned grid indices.
double independent_new_known(const nav_msgs::msg::OccupancyGrid & old_map,
  const nav_msgs::msg::OccupancyGrid & new_map) {
  std::vector<double> xs, ys;
  for (const auto * map : {&old_map, &new_map}) {
    for (uint32_t x=0; x<=map->info.width; ++x) {
      xs.push_back(map->info.origin.position.x + double(x)*map->info.resolution);
    }
    for (uint32_t y=0; y<=map->info.height; ++y) {
      ys.push_back(map->info.origin.position.y + double(y)*map->info.resolution);
    }
  }
  std::sort(xs.begin(),xs.end()); xs.erase(std::unique(xs.begin(),xs.end()),xs.end());
  std::sort(ys.begin(),ys.end()); ys.erase(std::unique(ys.begin(),ys.end()),ys.end());
  auto known=[](const nav_msgs::msg::OccupancyGrid & m,double x,double y) {
    const int i=int(std::floor((x-m.info.origin.position.x)/m.info.resolution));
    const int j=int(std::floor((y-m.info.origin.position.y)/m.info.resolution));
    return i>=0 && j>=0 && i<int(m.info.width) && j<int(m.info.height) &&
      m.data[size_t(j)*m.info.width+i]>=0;
  };
  double area=0;
  for(size_t j=1;j<ys.size();++j) {for(size_t i=1;i<xs.size();++i) {
    const double x=(xs[i-1]+xs[i])/2, y=(ys[j-1]+ys[j])/2;
    if(known(new_map,x,y) && !known(old_map,x,y)) {
      area+=(xs[i]-xs[i-1])*(ys[j]-ys[j-1]);
    }
  }}
  return area;
}

void ingest_pair(Fixture & f,const nav_msgs::msg::OccupancyGrid & a,
  const nav_msgs::msg::OccupancyGrid & b) {
  f.now=1000000000LL; f.core->ingestRawMapUpdate(OccupancyGrid2d(a));
  f.now=2000000000LL; f.core->ingestRawMapUpdate(OccupancyGrid2d(b));
}

TEST(OursEndgame,WorldAreaT1T7AndT8) {
  auto base=[]() {
    nav_msgs::msg::OccupancyGrid g; g.header.frame_id="map"; g.header.stamp.sec=1;
    g.info.resolution=1; g.info.width=8; g.info.height=8;
    g.info.origin.orientation.w=1; g.data.assign(64,-1);
    for(int y=2;y<6;++y) {for(int x=2;x<6;++x) {g.data[y*8+x]=0;}}
    return g;
  };
  auto check=[&](double dx,double dy,int extra_x,int extra_y,int revealed) {
    Fixture f("shadow"); auto a=base(),b=a;
    b.header.stamp.sec=2;
    b.info.origin.position.x=dx; b.info.origin.position.y=dy;
    b.info.width=8+extra_x; b.info.height=8+extra_y;
    b.data.assign(size_t(b.info.width)*b.info.height,-1);
    for(int y=0;y<int(b.info.height);++y) {for(int x=0;x<int(b.info.width);++x) {
      const double wx=dx+x+0.5, wy=dy+y+0.5;
      if(wx>=2 && wx<6 && wy>=2 && wy<6) {b.data[size_t(y)*b.info.width+x]=0;}
    }}
    if(revealed>=0) {b.data[size_t(revealed)]=0;}
    ingest_pair(f,a,b);
    EXPECT_TRUE(f.progress_resets.empty()) << dx << ',' << dy;
    EXPECT_EQ(f.progress_observations.size(),1U);
    const double expected=independent_new_known(a,b);
    EXPECT_GE(f.core->endgame_new_known_,expected);
    return f.core->endgame_new_known_;
  };
  {Fixture f("shadow"); auto a=base(),b=a; b.header.stamp.sec=2;
   ingest_pair(f,a,b); EXPECT_TRUE(f.progress_resets.empty());
   EXPECT_DOUBLE_EQ(f.core->endgame_new_known_,0.0);}
  EXPECT_NEAR(check(-1,0,1,0,-1),0,1e-9); // integer reindexing
  EXPECT_GT(check(-0.000001,0,0,0,-1),0); // micro shift is not reset
  EXPECT_GT(check(-0.5,0.3,1,1,-1),0); // 0.3–0.8 cells
  EXPECT_GT(check(-2.4,0,3,0,-1),0); // multi-cell fractional expansion
  EXPECT_GE(check(-1.4,-0.4,2,1,0),1.0); // clearly new map-edge known cell
  {Fixture f("shadow"); auto a=base(),b=a; b.header.stamp.sec=2;
   b.data[3*8+3]=-1; ingest_pair(f,a,b);
   ASSERT_EQ(f.progress_resets.size(),1U);
   EXPECT_NE(f.progress_resets[0].find("KNOWN_CELL_REVERTED_TO_UNKNOWN"),std::string::npos);}
}

TEST(OursEndgame,WorldAreaPropertyRandomIrregularAndReturnShift) {
  std::mt19937 rng(20261212); std::uniform_int_distribution<int> shift(-80,80), bit(0,1);
  for(int trial=0;trial<160;++trial) {
    Fixture f("shadow"); auto a=f.grid,b=f.grid;
    const double r=trial<80 ? 1.0 : 0.05;
    const double base_x=trial<80 ? 0.0 : -9.69262628104;
    const double base_y=trial<80 ? 0.0 : -2.82929462588;
    a.info.resolution=r; a.info.width=10; a.info.height=10;
    a.info.origin.position.x=base_x; a.info.origin.position.y=base_y;
    a.data.assign(100,-1);
    for(int y=2;y<8;++y) {for(int x=2;x<8;++x) {
      if(bit(rng)) {a.data[y*10+x]=0;}
    }}
    b=a; b.header.stamp.sec=2;
    b.info.origin.position.x=base_x+double(shift(rng))*r/100;
    b.info.origin.position.y=base_y+double(shift(rng))*r/100;
    b.info.width=12; b.info.height=12; b.data.assign(144,0);
    ingest_pair(f,a,b);
    ASSERT_TRUE(f.progress_resets.empty()) << trial;
    EXPECT_GE(f.core->endgame_new_known_,independent_new_known(a,b)) << trial;
    // Next map returns to the original origin; conservative cumulative
    // progress must not shrink even when the boundary moves back.
    auto c=b; c.header.stamp.sec=3; c.info.origin.position.x=base_x;
    c.info.origin.position.y=base_y; f.now=3000000000LL;
    f.core->ingestRawMapUpdate(OccupancyGrid2d(c));
    EXPECT_TRUE(f.progress_resets.empty()) << trial;
    EXPECT_GE(f.core->endgame_new_known_,independent_new_known(a,b)+
      independent_new_known(b,c)) << trial;
  }
}

TEST(OursEndgame,WorldAreaT9T12AndPolicyIsolation) {
  for(int mode=0;mode<6;++mode) {
    Fixture f("shadow"); auto a=f.grid,b=a; b.header.stamp.sec=2;
    if(mode==0) {b.header.frame_id="bad";}
    if(mode==1) {b.info.resolution=0.2;}
    if(mode==2) {b.info.origin.orientation.z=0.1;}
    if(mode==3) {b.data.pop_back();}
    if(mode==4) {b.info.origin.position.z=std::numeric_limits<double>::quiet_NaN();}
    if(mode==5) {b.info.origin.position.x=1e308;}
    ingest_pair(f,a,b); ASSERT_EQ(f.progress_resets.size(),1U);
    EXPECT_NE(f.progress_resets[0].find("MAP_GEOMETRY_OR_FRAME_INVALID")!=std::string::npos ||
      f.progress_resets[0].find("MAP_RESOLUTION_CHANGED")!=std::string::npos,false);
  }
  Fixture continuous("shadow");
  for(int i=1;i<=35;++i) {
    continuous.now=int64_t(i)*1000000000LL;
    continuous.grid.header.stamp.sec=i;
    continuous.grid.info.origin.position.x=0.0000001*i;
    continuous.pose.position.y=1+0.25*(i-1);
    continuous.core->ingestRawMapUpdate(OccupancyGrid2d(continuous.grid));
  }
  continuous.costs.header.stamp.sec=35;
  continuous.core->costmap=OccupancyGrid2d(continuous.costs);
  continuous.core->refresh_decision_map(); continuous.run();
  ASSERT_TRUE(continuous.progress_resets.empty());
  EXPECT_GE(continuous.core->endgame_progress_.back().stamp-
    continuous.core->endgame_progress_.front().stamp,30000000000LL);
  continuous.expect_condition("D",true);
  Fixture increasing("shadow");
  for(int x=30;x<70;++x) {increasing.grid.data[20*160+x]=-1;}
  for(int i=1;i<=35;++i) {
    increasing.now=int64_t(i)*1000000000LL;
    increasing.grid.header.stamp.sec=i;
    increasing.pose.position.y=1+0.25*(i-1);
    if(i<=35) {increasing.grid.data[20*160+29+i]=0;}
    increasing.core->ingestRawMapUpdate(OccupancyGrid2d(increasing.grid));
  }
  increasing.costs.header.stamp.sec=35; increasing.core->costmap=OccupancyGrid2d(increasing.costs);
  increasing.core->refresh_decision_map(); increasing.run();
  EXPECT_GT(increasing.core->endgame_new_known_,0.25);
  increasing.expect_condition("D",false);
}

TEST(OursEndgame,WorldAreaBookstoreScaleRuntime) {
  Fixture f("shadow"); f.grid.info.width=358; f.grid.info.height=401;
  f.grid.info.resolution=0.05; f.grid.data.assign(358*401,0);
  auto a=f.grid,b=a; b.header.stamp.sec=2;
  b.info.origin.position.x=-0.023; b.info.origin.position.y=0.000041;
  const auto start=std::chrono::steady_clock::now(); ingest_pair(f,a,b);
  const auto us=std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now()-start).count();
  EXPECT_TRUE(f.progress_resets.empty());
  EXPECT_EQ(f.progress_observations.size(),1U);
  std::cout << "WORLD_PROGRESS_BENCH cells=" << b.data.size()
    << " wall_us=" << us << " comparison_dynamic_buffer_bytes=0"
    << " existing_previous_map_bytes=" << a.data.size() << '\n';
}
} }

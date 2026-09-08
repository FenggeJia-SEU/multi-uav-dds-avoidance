#include "multi_uav/formation/FormationController.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace multi_uav;
namespace {
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
void near(double a,double b,const char* why) { check(std::abs(a-b)<1e-9,why); }
core::UavState state(core::UavId id,core::TimestampMs t,double east) {
    core::UavState s; s.uav_id=id;s.timestamp_ms=t;s.position.east_m=east;s.position.up_m=5;return s;
}
core::FormationCommand command() {
    core::FormationCommand c; c.target_uav_id=2;c.leader_uav_id=1;c.sequence_number=1;
    c.timestamp_ms=1000;c.valid_until_ms=2000;c.active=true;c.offset.east_m=-4;c.max_speed_mps=2;return c;
}
void stopped(const formation::FormationControlResult& r,formation::FormationTrackingStatus status) {
    check(r.status==status,"wrong hold reason");
    near(r.preferred_velocity.east_mps,0,"hold east");near(r.preferred_velocity.north_mps,0,"hold north");
    near(r.preferred_velocity.up_mps,0,"hold up");
}
}
int main() {
    try {
        using namespace formation;
        FormationControllerConfig cfg;cfg.follower_id=2;cfg.leader_id=1;
        FormationController controller(cfg);auto c=command();auto self=state(2,1000,6),leader=state(1,1000,10);
        stopped(controller.update(self,&leader,1000),FormationTrackingStatus::WAITING);
        check(controller.acceptCommand(c,1000),"valid command rejected");
        leader.velocity.east_mps=1; self.velocity.east_mps=1;
        auto r=controller.update(self,&leader,1000);
        check(r.tracking(),"tracking missing");near(r.error_m,0,"slot error");near(r.preferred_velocity.east_mps,1,"leader feed-forward");
        leader.position.north_m=2;leader.position.up_m=6;
        r=controller.update(self,&leader,1000);near(r.target.north_m,2,"measured leader north ignored");near(r.target.up_m,6,"measured leader height ignored");
        near(std::hypot(std::hypot(r.preferred_velocity.east_mps,r.preferred_velocity.north_mps),r.preferred_velocity.up_mps),2,"3D command speed cap");
        stopped(controller.update(self,nullptr,1000),FormationTrackingStatus::LEADER_UNAVAILABLE);
        auto invalid=leader; invalid.uav_id=3;
        stopped(controller.update(self,&invalid,1000),FormationTrackingStatus::LEADER_UNAVAILABLE);
        invalid=leader;invalid.timestamp_ms=1001;
        stopped(controller.update(self,&invalid,1000),FormationTrackingStatus::LEADER_UNAVAILABLE);
        invalid=leader;invalid.velocity.up_mps=std::numeric_limits<double>::quiet_NaN();
        stopped(controller.update(self,&invalid,1000),FormationTrackingStatus::LEADER_UNAVAILABLE);
        auto bad_self=self;bad_self.position.east_m=std::numeric_limits<double>::infinity();
        stopped(controller.update(bad_self,&leader,1000),FormationTrackingStatus::INVALID_SELF);
        self.timestamp_ms=1300;
        check(controller.update(self,&leader,1300).tracking(),"300ms boundary should be valid");
        self.timestamp_ms=1301;
        stopped(controller.update(self,&leader,1301),FormationTrackingStatus::LEADER_UNAVAILABLE);
        // Future/expired/high sequence commands must not poison the valid sequence baseline.
        auto bad=c;bad.sequence_number=999;bad.timestamp_ms=1400;bad.valid_until_ms=2400;
        check(!controller.acceptCommand(bad,1301),"future command accepted");
        bad=c;bad.sequence_number=999;bad.valid_until_ms=1200;
        check(!controller.acceptCommand(bad,1301),"expired command accepted");
        bad=c;bad.sequence_number=999;bad.leader_uav_id=3;
        check(!controller.acceptCommand(bad,1301),"foreign leader accepted");
        bad=c;bad.sequence_number=999;bad.target_uav_id=0;
        check(!controller.acceptCommand(bad,1301),"broadcast accepted");
        bad=c;bad.sequence_number=999;bad.offset.up_m=std::numeric_limits<double>::quiet_NaN();
        check(!controller.acceptCommand(bad,1301),"NaN offset accepted");
        c.sequence_number=2;c.timestamp_ms=1301;c.active=false;
        check(controller.acceptCommand(c,1301),"valid disable rejected after bad samples");
        stopped(controller.update(self,&leader,1301),FormationTrackingStatus::DISABLED);
        c.active=true;check(!controller.acceptCommand(c,1301),"duplicate re-enabled formation");
        c.sequence_number=3;check(controller.acceptCommand(c,1301),"resume rejected");
        stopped(controller.update(self,&leader,2000),FormationTrackingStatus::COMMAND_EXPIRED);
        stopped(controller.update(self,&leader,1999),FormationTrackingStatus::CLOCK_ROLLBACK);
        stopped(controller.update(self,&leader,2000),FormationTrackingStatus::WAITING);
        c.valid_until_ms=3000;check(!controller.acceptCommand(c,2000),"rollback reset sequence baseline");
        controller.reset();c=command();check(controller.acceptCommand(c,1000),"explicit reset failed");
        self=state(2,1100,6.1);leader=state(1,1000,10);self.velocity.east_mps=leader.velocity.east_mps=1;
        r=controller.update(self,&leader,1200);near(r.error_m,0,"states not aligned to same time");near(r.preferred_velocity.east_mps,1,"projection feed-forward");
        leader.position.east_m=std::numeric_limits<double>::max();self.position.east_m=-std::numeric_limits<double>::max();
        stopped(controller.update(self,&leader,1200),FormationTrackingStatus::INVALID_RESULT);
        for (auto shape : {FormationShape::TRIANGLE,FormationShape::LINE,FormationShape::COLUMN}) {
            const auto a=formationOffset(shape,0,4),b=formationOffset(shape,1,4);
            check(std::hypot(a.east_m-b.east_m,a.north_m-b.north_m)>=4,"nominal slot spacing");
        }
        bool threw=false;try {formationOffset(FormationShape::TRIANGLE,32,4);}catch(const std::invalid_argument&){threw=true;}
        check(threw,"invalid shape index accepted");
        threw=false;cfg.max_speed_mps=0;try {FormationController bad_config(cfg);}catch(const std::invalid_argument&){threw=true;}
        check(threw,"invalid config accepted");
        c=command();c.valid_until_ms=std::numeric_limits<core::TimestampMs>::max();
        check(!core::validFormationCommand(c),"unbounded lease accepted");
        std::cout<<"Formation controller contracts passed\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<"[FAIL] "<<e.what()<<'\n';return 1;}
}

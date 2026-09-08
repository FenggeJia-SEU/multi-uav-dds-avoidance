#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/formation/FormationFollower.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace multi_uav;
void check(bool value,const char* message) { if(!value) throw std::runtime_error(message); }
core::UavState state(core::UavId id,double e,double n) {
    core::UavState s;s.uav_id=id;s.position.east_m=e;s.position.north_m=n;s.position.up_m=5;return s;
}
void run(formation::FormationShape shape,const char* name) {
    communication::MockCommunication leader_bus, left_bus, right_bus;
    check(leader_bus.start(1)&&left_bus.start(2)&&right_bus.start(3),"bus startup");
    formation::FormationControllerConfig cfg;cfg.leader_id=1;cfg.follower_id=2;
    formation::FormationFollower left(left_bus,cfg);cfg.follower_id=3;
    formation::FormationFollower right(right_bus,cfg);
    auto l=state(1,0,0),a=state(2,-8,8),b=state(3,-12,-8);
    core::FormationCommand ca,cb;
    ca.target_uav_id=2;cb.target_uav_id=3;ca.leader_uav_id=cb.leader_uav_id=1;
    ca.active=cb.active=true;ca.max_speed_mps=cb.max_speed_mps=3;
    ca.offset=formation::formationOffset(shape,0,4);cb.offset=formation::formationOffset(shape,1,4);
    double final_error=0;unsigned held=0;std::uint64_t seq=0;
    for(unsigned tick=0;tick<=400;++tick) {
        const core::TimestampMs now=100000+tick*100;
        l.timestamp_ms=a.timestamp_ms=b.timestamp_ms=now;
        // Measured leader changes course, then stops; there is no virtual anchor script.
        l.velocity.east_mps=tick<150 ? 0.8 : 0;
        l.velocity.north_mps=tick>=100 && tick<200 ? 0.4 : 0;
        const bool outage=tick>=220 && tick<240;
        if(!outage) {
            check(leader_bus.publishState(l),"leader state publication");
            ca.sequence_number=cb.sequence_number=++seq;
            ca.timestamp_ms=cb.timestamp_ms=now;ca.valid_until_ms=cb.valid_until_ms=now+1000;
            check(leader_bus.publishFormationCommand(ca)&&leader_bus.publishFormationCommand(cb),"formation publication");
        }
        const auto ar=left.tick(a,now),br=right.tick(b,now);
        if(tick>=224 && tick<240) {
            check(!ar.tracking()&&!br.tracking(),"missing leader did not hold");
            check(ar.preferred_velocity.east_mps==0 && br.preferred_velocity.north_mps==0,"hold velocity");++held;
        }
        for(auto* s : {&a,&b}) {
            const auto& v=s==&a ? ar.preferred_velocity : br.preferred_velocity;
            s->velocity=v;s->position.east_m+=v.east_mps*0.1;
            s->position.north_m+=v.north_mps*0.1;s->position.up_m+=v.up_mps*0.1;
        }
        l.position.east_m+=l.velocity.east_mps*0.1;l.position.north_m+=l.velocity.north_mps*0.1;
        final_error=std::max(ar.error_m,br.error_m);
        if(tick==400) check(ar.tracking()&&br.tracking(),"tracking did not recover");
    }
    check(final_error<0.01 && held==16,"formation convergence or outage regression");
    std::cout<<name<<": PASS, final_max_error_m="<<final_error<<", held_ticks="<<held<<'\n';
}
}
int main() {
    try {
        run(multi_uav::formation::FormationShape::TRIANGLE,"TRIANGLE");
        run(multi_uav::formation::FormationShape::LINE,"LINE");
        run(multi_uav::formation::FormationShape::COLUMN,"COLUMN");
        std::cout<<"Measured leader -> FORMATION_COMMAND -> two followers: PASS (Mock simulation only)\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<"[FAIL] "<<e.what()<<'\n';return 1;}
}

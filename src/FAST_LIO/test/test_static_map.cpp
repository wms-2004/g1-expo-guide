#include "static_map_worker.hpp"
#include <chrono>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <condition_variable>
#include <random>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(__func__) + ": " + #x); } while (0)
using namespace fastlio_static;
static Config config() {
    Config c; c.resolution = 0.2; c.confirm_scans = 3; c.confirm_seconds = 0.2;
    c.remove_misses = 3; c.min_range = 0.5; c.max_range = 20;
    return c;
}
const Point origin{0.05, 0.05, 0.05, 0};
const Point wall{6.05, 0.05, 0.05, 20};
const Point person{2.05, 0.05, 0.05, 10};
static void seed(Map& m, const std::vector<Point>& pts, double start = 0) {
    for (int i = 0; i < 3; ++i) m.update(origin, pts, start + i*0.1);
}
static void confirmation_and_duplicates() {
    Map m(config()); std::vector<Point> duplicate(100, wall);
    auto s = m.update(origin, duplicate, 0);
    CHECK(s.hit_cells == 1); CHECK(m.confirmedCount() == 0);
    CHECK(!m.update(origin, duplicate, 0).accepted);
    m.update(origin, duplicate, 0.1); CHECK(m.confirmedCount() == 0);
    m.update(origin, duplicate, 0.2); CHECK(m.confirmedCount() == 1);
    CHECK(m.snapshot()[0].intensity == 20);
}
static void moving_trace_and_stale_candidates() {
    Map m(config());
    for (int i = 0; i < 20; ++i)
        m.update(origin, {{2.05+i*0.4, 1.05, 0.05, 1}, wall}, i*0.1);
    CHECK(m.confirmedCount() == 1); // Only the wall survived multiple frames.
    auto s = m.update(origin, {wall}, 5);
    CHECK(s.cells == 1); CHECK(m.confirmedCount() == 1);
    Map gap(config());
    gap.update(origin, {wall}, 0); gap.update(origin, {wall}, 10);
    gap.update(origin, {wall}, 10.1); CHECK(gap.confirmedCount() == 0);
    gap.update(origin, {wall}, 10.2); CHECK(gap.confirmedCount() == 1);
}
static void remove_and_reinsert() {
    Map m(config()); seed(m, {person, wall}); CHECK(m.confirmedCount() == 2);
    m.update(origin, {wall}, 0.3); CHECK(m.confirmedCount() == 2);
    m.update(origin, {wall}, 0.4); CHECK(m.confirmedCount() == 2);
    auto s = m.update(origin, {wall}, 0.5);
    CHECK(s.removed == 1); CHECK(m.confirmedCount() == 1);
    seed(m, {person, wall}, 0.6); CHECK(m.confirmedCount() == 2);
}
static void occlusion_and_absence_preserve_walls() {
    Map m(config()); seed(m, {wall});
    for (int i = 0; i < 20; ++i) m.update(origin, {person}, 0.3+i*0.1);
    CHECK(m.confirmedCount() == 2); // Near return must not erase the hidden wall.
    m.update(origin, {}, 1000); CHECK(m.confirmedCount() == 2);
    m.update({100,100,100,0}, {{105,100,100,0}}, 1001);
    CHECK(m.confirmedCount() == 2); // Leaving an area must not erase old geometry.
}
static void hit_priority_and_endpoint_guard() {
    Map m(config()); seed(m, {person});
    for (int i = 0; i < 10; ++i) m.update(origin, {person, wall}, 0.3+i*0.1);
    CHECK(m.confirmedCount() == 2); // A second ray cannot erase a same-frame hit.
    Map close(config()); Point edge{4.05, 0.05, 0.05, 0}; seed(close, {edge});
    for (int i = 0; i < 10; ++i) close.update(origin, {{4.25,0.05,0.05,0}}, 0.3+i*0.1);
    CHECK(close.confirmedCount() == 2); // Range jitter near a surface is protected.
}
static void one_miss_per_scan_and_reset() {
    Map m(config()); seed(m, {person});
    std::vector<Point> rays(100, wall);
    m.update(origin, rays, 0.3); CHECK(m.confirmedCount() == 1);
    m.update(origin, {person}, 0.4); // A re-observation cancels old free evidence.
    m.update(origin, rays, 0.5); m.update(origin, rays, 0.6);
    CHECK(m.confirmedCount() == 2); // The background is now confirmed too.
    m.update(origin, rays, 0.7); CHECK(m.snapshot()[0].x == wall.x);
}
static void negative_diagonal_and_nonzero_origin() {
    for (auto ends : std::vector<std::pair<Point,Point>>{
            {{-2.05,0.05,0.05,0},{-6.05,0.05,0.05,0}},
            {{2.05,2.05,2.05,0},{6.05,6.05,6.05,0}}}) {
        Map m(config()); seed(m, {ends.first});
        for (int i = 0; i < 3; ++i) m.update(origin, {ends.second}, 0.3+i*0.1);
        CHECK(m.confirmedCount() == 1); CHECK(m.snapshot()[0].x == ends.second.x);
    }
    Map shifted(config()); Point sensor{10.05,0.05,0.05,0};
    Point object{12.05,0.05,0.05,0}, background{16.05,0.05,0.05,0};
    for (int i=0;i<3;++i) shifted.update(sensor,{object},i*.1);
    for (int i=0;i<3;++i) shifted.update(sensor,{background},.3+i*.1);
    CHECK(shifted.confirmedCount() == 1); CHECK(shifted.snapshot()[0].x == background.x);
}
static void range_blind_and_invalid_inputs() {
    auto c = config(); c.max_range=5;
    Map m(c); seed(m, {person});
    for (int i = 0; i < 3; ++i) m.update(origin, {wall}, 0.3+i*0.1);
    CHECK(m.confirmedCount() == 0); // Real distant returns clear near cells only.
    auto nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(!m.update({nan,0,0,0}, {person}, 1).accepted);
    CHECK(!m.update(origin, {person}, nan).accepted);
    auto s = m.update(origin, {{nan,0,0,0}, {0.1,0.05,0.05,0}}, 1);
    CHECK(s.hit_cells == 0);
    c.resolution = 0; bool threw=false;
    try { Map bad(c); } catch (const std::invalid_argument&) { threw=true; }
    CHECK(threw);
}
static void limits_and_preview() {
    auto c = config(); c.max_cells=2; c.max_rays=1;
    Map m(c); std::vector<Point> pts{{2,1,1,0},{3,2,2,0},{4,3,3,0}};
    auto s=m.update(origin,pts,0); CHECK(s.capacity_drops == 1); CHECK(s.rays <= 1);
    for(int i=1;i<=3;++i) m.update(origin,pts,i*.1);
    CHECK(m.confirmedCount() == 2); CHECK(m.snapshot(1).size() <= 1);
    CHECK(m.snapshot(0,{100,100,100,0},1).empty());
}
static void worker_drain_and_bounded_queue() {
    std::mutex mutex; std::condition_variable cv; bool entered=false, release=false;
    std::atomic<int> calls{0};
    Worker w(config(), [&](const Map&, const Stats&, const Scan&) {
        if (++calls == 1) {
            std::unique_lock<std::mutex> lock(mutex); entered=true; cv.notify_one();
            cv.wait(lock,[&]{return release;});
        }
    });
    w.submit({origin,{wall},0});
    { std::unique_lock<std::mutex> lock(mutex); cv.wait(lock,[&]{return entered;}); }
    for (int i=1;i<=10;++i) w.submit({origin,{wall},i*.1});
    CHECK(w.dropped() == 8);
    { std::lock_guard<std::mutex> lock(mutex); release=true; } cv.notify_one();
    w.stop(); CHECK(calls == 3); CHECK(!w.error());
    // The large dropped time gap prevents an unsupported confirmation.
    CHECK(w.map().confirmedCount() == 0);
    w.stop(); // Shutdown is idempotent.
}
static void worker_error_propagation() {
    Worker w(config(), [](const Map&,const Stats&,const Scan&){throw std::runtime_error("test callback");});
    w.submit({origin,{wall},0}); w.stop(); CHECK(bool(w.error()));
}
static Config sparse_mapping_config() {
    Config c;c.max_hit_gap=2.;c.candidate_ttl=6.;
    return c;
}
static void sparse_static_reobservations_are_confirmed() {
    Map relaxed(sparse_mapping_config()),old;
    for(int i=0;i<76;++i) {
        relaxed.update(origin,{wall},i*.8);
        old.update(origin,{wall},i*.8);
    }
    CHECK(relaxed.confirmedCount()==1);
    CHECK(old.confirmedCount()==0); // Longer total scan time cannot fix a short gap window.
}
static void sparse_window_does_not_confirm_single_pass_moving_trace() {
    Map m(sparse_mapping_config());
    for(int i=0;i<20;++i)
        m.update(origin,{{2.05+i*.4,1.05,.05,1},wall},i*.8);
    CHECK(m.confirmedCount()==1);
    CHECK(m.snapshot()[0].x==wall.x);
}
static void sparse_window_preserves_free_evidence_reset_and_removal() {
    Map m(sparse_mapping_config());
    m.update(origin,{person},0.);
    m.update(origin,{wall},.4); // Real free evidence resets candidate confirmation.
    for(int i=1;i<=4;++i)m.update(origin,{person},i*.8);
    CHECK(m.confirmedCount()==0);
    m.update(origin,{person},4.);CHECK(m.confirmedCount()==1);
    for(int i=1;i<=4;++i)m.update(origin,{wall},4.+i*.1);
    CHECK(m.confirmedCount()==1);
    auto s=m.update(origin,{wall},4.5);
    CHECK(s.removed==1);
    CHECK(m.confirmedCount()==1);CHECK(m.snapshot()[0].x==wall.x);
}
static void sparse_candidates_expire_but_confirmed_geometry_does_not_age_out() {
    Map m(sparse_mapping_config());m.update(origin,{person},0.);
    CHECK(m.update(origin,{},6.1).cells==0);
    for(int i=0;i<5;++i)m.update(origin,{wall},7.+i*.8);
    CHECK(m.confirmedCount()==1);
    m.update(origin,{},30.);CHECK(m.confirmedCount()==1);
}
static void benchmark() {
    // Dense stationary walls plus moving returns. Not a hardware accuracy test.
    Config c; Map m(c); std::vector<Point> pts;
    for(int y=-100;y<=100;++y) for(int z=-10;z<=20;++z)
        pts.push_back({12.05,y*.1+.05,z*.1+.05,20});
    auto start=std::chrono::steady_clock::now();
    Stats stats;
    for(int i=0;i<20;++i) {
        auto scan=pts; scan.push_back({2+i*.3,.05,.05,10});
        stats=m.update(origin,scan,i*.1);
    }
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()/20;
    std::cout << "benchmark: " << pts.size() << " points, " << stats.rays
              << " rays, " << m.confirmedCount() << " static cells, " << ms << " ms/scan\n";
    CHECK(m.confirmedCount() > 1000); CHECK(ms < 1000);
}
int main() {
    confirmation_and_duplicates(); moving_trace_and_stale_candidates(); remove_and_reinsert();
    occlusion_and_absence_preserve_walls(); hit_priority_and_endpoint_guard();
    one_miss_per_scan_and_reset(); negative_diagonal_and_nonzero_origin();
    range_blind_and_invalid_inputs(); limits_and_preview();
    worker_drain_and_bounded_queue(); worker_error_propagation(); benchmark();
    sparse_static_reobservations_are_confirmed();
    sparse_window_does_not_confirm_single_pass_moving_trace();
    sparse_window_preserves_free_evidence_reset_and_removal();
    sparse_candidates_expire_but_confirmed_geometry_does_not_age_out();
    std::cout << "16 static-map scenarios passed\n";
}

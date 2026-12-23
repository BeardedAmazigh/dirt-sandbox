// The loading screen's progress (app/loading.hpp): the shares add up, the bar follows the work and only goes forward,
// from another thread too, and the screen fades out only once everything is ready.
#include "app/loading.hpp"

#include <cmath>
#include <cstdio>
#include <thread>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

int main() {
    using namespace app;
    double sum = 0;
    for (const auto& s : kLoadSteps) { CHECK(s.share > 0); sum += s.share; }
    CHECK(std::abs(sum - 1) < 1e-9);

    LoadProgress p;
    CHECK(p.fraction() == 0);
    std::thread loader([&] {
        for (int s = 0; s <= int(LoadStage::done); ++s) {
            p.begin(LoadStage(s));
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
    });
    double last = 0;
    while (p.stage() != LoadStage::done) {
        const double f = p.fraction();
        CHECK(f >= last - 1e-12 && f <= 1);
        last = f;
    }
    loader.join();
    CHECK(p.fraction() == 1);
    LoadProgress q;
    q.begin(LoadStage::pictures);
    const double a = q.fraction();
    q.part(0.5);
    CHECK(q.fraction() > a && q.fraction() < 1);
    CHECK(!q.cancelled());
    q.cancel();
    CHECK(q.cancelled());

    SplashFade f;
    double shown = 0;
    for (int i = 0; i < 600; ++i) {  // 10 s with 40% done: near 40%, never past it, the game still covered
        f.update(1 / 60.0, 0.4, false);
        CHECK(f.shown >= shown && f.shown <= 0.4 + 1e-12);
        shown = f.shown;
    }
    CHECK(shown > 0.399 && f.cover() == 1 && f.fade_in() == 1);
    f.update(5, 0.4, false);  // a long frame
    CHECK(f.shown <= 0.4 + 1e-12);
    int n = 0;
    double cover = 1;
    while (!f.gone() && n < 600) {
        f.update(1 / 60.0, 1, true);
        CHECK(f.cover() <= cover);
        if (f.cover() < 1) CHECK(f.shown == 1);
        cover = f.cover();
        ++n;
    }
    CHECK(f.gone() && n > 60 && n < 300);
    std::printf(fails ? "%d failures\n" : "loading: ok\n", fails);
    return fails ? 1 : 0;
}

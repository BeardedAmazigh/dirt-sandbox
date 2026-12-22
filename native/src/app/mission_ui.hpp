// The first mission on screen (docs/NATIVE_MISSION.md, M3): the briefing, the objective tracker (progress, the
// lake's level against the ground under you, the time), the message feed, contextual tips, markers in the 3D
// view (the lake, the river, the suggested route's stakes, the water's front) and the win card.
#pragma once

#include <deque>
#include <string>
#include <vector>

#include "app/hud.hpp"
#include "app/mission.hpp"
#include "render/view.hpp"

namespace app {

class MissionUi {
public:
    struct Frame {
        const mission::Mission* m = nullptr;
        render::Camera camera;      // the 3D view's camera this frame (for the markers)
        double you_x = 0, you_z = 0;  // the machine driven
        double ground_y = 0;         // the ground under it
        std::string machine;         // its name ("EXCAVATOR")
        bool help_open = false;      // the controls panel (H) is open: tips step aside
        std::vector<std::pair<std::string, double>> team;  // multiplayer: each player and the earth they moved (m3)
    };

    void push(const mission::Event& e);
    /// Draws everything; Enter (or a click) closes the briefing and the win card (see key()).
    void draw(const hud::Fonts& f, const Frame& fr, double dt);
    /// Return pressed: closes whichever card is open. True if it was used.
    bool enter();
    /// The briefing or the win card is open (the game's keys still work under them).
    bool card_open() const { return briefing || win_card; }

    bool briefing = true;
    bool win_card = false;

private:
    struct Msg {
        std::string text;
        double age = 0;
        bool big = false;
    };
    std::deque<Msg> feed_;
    double clock_ = 0, won_at_ = -1;
    bool started_ = false;
};

}  // namespace app

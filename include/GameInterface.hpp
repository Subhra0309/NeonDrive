#pragma once

// =====================================
// NEONDRIVE MODULE: GameInterface.hpp
// =====================================


// =====================================
// COMPONENT: HUDState.hpp
// =====================================


#include <algorithm>
#include <cmath>
#include <string>

namespace NeonHUD {

enum class Page {
    Main,
    Playing,
    Pause,
    Controls
};

struct Buttons {
    bool escape=false,enter=false;
    bool up=false,down=false,mouse=false;
    bool left=false,right=false,nightToggle=false;
    bool gameToggle=false;
};


namespace MainMenuGeometry {

    struct Rect {

        double x,y,w,h;

        bool contains(double px,double py)const{

            return px>=x && px<=x+w &&
                   py>=y && py<=y+h;
        }
    };

    inline constexpr Rect day{160,105,314,58};
    inline constexpr Rect night{486,105,314,58};

    inline constexpr Rect taxi{160,195,640,64};
    inline constexpr Rect challenge{160,269,640,64};

    inline constexpr Rect start{160,343,640,46};
    inline constexpr Rect controls{160,399,640,46};
    inline constexpr Rect quit{160,455,640,46};
}

struct Layout {

    double scale,x,y;

    explicit Layout(int w,int h)
        :scale(std::max(
            .001,std::min(w/960.,h/540.)
        )),
        x((w-960*scale)/2),
        y((h-540*scale)/2) {}

    int hit(double px,double py,Page page) const {

        const double a=(px-x)/scale;
        const double b=(py-y)/scale;

        if(page==Page::Main){

            namespace G=MainMenuGeometry;

            if(G::day.contains(a,b))return 3;
            if(G::night.contains(a,b))return 4;

            if(G::taxi.contains(a,b))return 5;
            if(G::challenge.contains(a,b))return 6;

            if(G::start.contains(a,b))return 0;
            if(G::controls.contains(a,b))return 1;
            if(G::quit.contains(a,b))return 2;

            return -1;
        }



        if(page==Page::Controls)
            return a>=330&&a<=630&&
                   b>=442&&b<=484 ? 0:-1;

        if(page==Page::Main || page==Page::Pause){

            if(b>=190 && b<=220){

                if(a>=330 && a<=475)return 3;

                if(a>=485 && a<=630)return 4;
            }
        }

        if(page==Page::Main && b>=400 && b<=430){

            if(a>=330 && a<=475)return 5;

            if(a>=485 && a<=630)return 6;
        }

        for(int i=0;i<3;++i)
            if(a>=330&&a<=630&&
               b>=230+i*58&&b<=272+i*58)
                return i;

        return -1;
    }
};

class Menu {

    Page page_,back_=Page::Main;

    Buttons last_{};

    int selected_=0;

    bool quit_=false,blockMouse_=false;
    bool night_=false;
    bool timeChallenge_=false;

    void activate(int item) {

        if(page_==Page::Controls){

            page_=back_;
            selected_=1;

            return;
        }

        if(item==0){

            page_=Page::Playing;
            selected_=0;

        }else if(item==1){

            back_=page_;
            page_=Page::Controls;
            selected_=0;

        }else if(item==2){

            quit_=true;
        }

        else if(item==3){

            night_=false;

        }else if(item==4){

            night_=true;
        }

        else if(item==5 && page_==Page::Main){

            timeChallenge_=false;

        }else if(item==6 && page_==Page::Main){

            timeChallenge_=true;
        }
    }

public:

    explicit Menu(bool skip=false)
        :page_(skip?Page::Playing:Page::Main){}

    Page page()const{return page_;}

    int selected()const{return selected_;}

    bool quit()const{return quit_;}

    bool night()const{return night_;}

    bool timeChallenge()const{

        return timeChallenge_;
    }

    void setNight(bool value){night_=value;}

    // True means simulation must remain paused.

    bool update(Buttons b,int hover,bool mapOpen){

        bool esc=b.escape&&!last_.escape;
        bool enter=b.enter&&!last_.enter;

        bool up=b.up&&!last_.up;
        bool down=b.down&&!last_.down;

        bool click=b.mouse&&!last_.mouse;

        const bool left=b.left&&!last_.left;

        const bool right=b.right&&!last_.right;

        const bool toggle=
            b.nightToggle&&!last_.nightToggle;

        const bool gameToggle=

            b.gameToggle&&!last_.gameToggle;

        last_=b;

        if(mapOpen)
            return false;

        if(page_==Page::Playing){

            if(blockMouse_){

                blockMouse_=b.mouse;

                return true;
            }

            if(esc){

                page_=Page::Pause;
                selected_=0;

                return true;
            }

            if(toggle)night_=!night_;

            return false;
        }

        if(esc){

            if(page_==Page::Pause)
                page_=Page::Playing;

            else if(page_==Page::Controls){

                page_=back_;
                selected_=1;
            }

            return true;
        }

        if(page_!=Page::Controls){

            if(page_==Page::Main && gameToggle){

                timeChallenge_=!timeChallenge_;
            }

            if(left)night_=false;

            if(right)night_=true;

            if(up)
                selected_=(selected_+2)%3;

            if(down)
                selected_=(selected_+1)%3;
        }

        if(click&&hover>=0)
            activate(hover);

        else if(enter)
            activate(selected_);

        if(page_==Page::Playing&&b.mouse)
            blockMouse_=true;

        return true;
    }
};

struct Telemetry {

    bool sessionActive=false;

    bool timeChallenge=false;

    std::string countdown="01:00";


    double speed=0,health=100;
    double deadTime=0,respawnDelay=5;
    double hold=0,dwell=1.5;

    char gear='N';

    unsigned rides=0,cancelled=0;

    bool destroyed=false;
    bool braking=false;
    bool mission=false;

    std::string status="FREE DRIVE";

    int kmh()const{

        return int(std::round(
            std::clamp(
                std::abs(speed)*3.6,0.,999.
            )
        ));
    }

    double healthFraction()const{

        return std::clamp(health/100.,0.,1.);
    }

    double progress()const{

        return dwell>0
            ?std::clamp(hold/dwell,0.,1.)
            :0.;
    }

    int remaining()const{

        return int(std::ceil(
            std::max(0.,respawnDelay-deadTime)-1e-9
        ));
    }
};

}


// =====================================
// COMPONENT: GameSession.hpp
// =====================================


#include <algorithm>
#include <cmath>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace NeonSession {

enum class Mode {
    Taxi,
    Time
};

enum class Result {
    Running,
    Completed,
    Destroyed,
    Timeout,
    NoRoute
};

inline constexpr double duration = 60.0;
inline constexpr double resultSeconds = 2.0;

struct Session {
    Mode mode = Mode::Taxi;
    Result result = Result::Running;
    bool started = false;
    double remaining = duration;

    void start(Mode m) {
        mode = m;
        result = Result::Running;
        started = true;
        remaining = duration;
    }

    bool finished() const {
        return started && result != Result::Running;
    }

    bool timed() const {
        return started && mode == Mode::Time;
    }

    void update(
        double dt,
        unsigned rides,
        bool reached,
        bool destroyed
    ) {
        if (!started || finished()) return;

        if (destroyed) {
            result = Result::Destroyed;
            return;
        }

        if (mode == Mode::Taxi) {
            if (rides >= 2) {
                result = Result::Completed;
            }
            return;
        }

        if (std::isfinite(dt) && dt > 0.0) {
            remaining = std::max(0.0, remaining - dt);
        }

        if (remaining <= 0.0) {
            result = Result::Timeout;
        } else if (reached) {
            result = Result::Completed;
        }
    }

    std::string clock() const {
        int s = int(std::ceil(remaining));
        auto two = [](int n) {
            return std::string(n < 10 ? "0" : "") + std::to_string(n);
        };
        return two(s / 60) + ":" + two(s % 60);
    }
};

// ==========================================
// RANDOM REACHABLE CHALLENGE DESTINATION
// ==========================================

template<class Network, class Point, class RNG>
std::optional<Point> chooseDestination(
    const Network& net,
    Point start,
    RNG& rng
) {
    std::vector<Point> choices;

    for (const auto& e : net.edges) {
        if (e.closed) continue;

        const auto& a = net.nodes[e.a];
        const auto& b = net.nodes[e.b];

        Point p{
            (a.x + b.x) * 0.5,
            (a.z + b.z) * 0.5
        };

        auto route = net.solve(start, p);

        if (
            route.valid &&
            route.length >= 200.0 &&
            route.length <= 500.0
        ) {
            choices.push_back(p);
        }
    }

    if (choices.empty()) {
        return std::nullopt;
    }

    return choices[
        std::uniform_int_distribution<std::size_t>(
            0, choices.size() - 1
        )(rng)
    ];
}

}


// =====================================
// COMPONENT: GameHUD.hpp
// =====================================


#include "Navigation.hpp"
// Integrated dependency: HUDState.hpp

namespace CityNav {

class GameHUD {

    using Color=MapScene::Color;
    using Page=NeonHUD::Page;

    MapScene& map_;

    NeonHUD::Menu menu_;

    int hover_=-1;

    static constexpr Color
        base{.035f,.055f,.08f},
        panel{.07f,.105f,.14f},
        border{.16f,.22f,.28f},
        white{.94f,.97f,1},
        muted{.64f,.71f,.78f},
        cyan{.14f,.83f,.92f},
        green{.13f,.77f,.37f},
        gold{1,.76f,.22f},
        red{1,.28f,.27f};


public:

    explicit GameHUD(
        MapScene& map,bool skip=false
    ):map_(map),menu_(skip){}


    bool playing()const{

        return menu_.page()==Page::Playing;
    }

    bool quit()const{

        return menu_.quit();
    }

    bool night()const{return menu_.night();}

    bool timeChallenge()const{

        return menu_.timeChallenge();
    }

    void setNight(bool value){

        menu_.setNight(value);
    }


    // ======================================
    // MENU INPUT
    // ======================================

    bool input(
        GLFWwindow* window,int w,int h
    ){

        int ww=0,wh=0;

        glfwGetWindowSize(window,&ww,&wh);

        if(ww<=0||wh<=0)
            return !playing();

        double x,y;

        glfwGetCursorPos(window,&x,&y);

        NeonHUD::Layout l(w,h);

        hover_=l.hit(
            x*w/ww,y*h/wh,
            menu_.page()
        );

        auto key=[&](int k){

            return glfwGetKey(window,k)==GLFW_PRESS;
        };

        return menu_.update(
            {
                key(GLFW_KEY_ESCAPE),
                key(GLFW_KEY_ENTER),
                key(GLFW_KEY_UP),
                key(GLFW_KEY_DOWN),

                glfwGetMouseButton(
                    window,
                    GLFW_MOUSE_BUTTON_LEFT
                )==GLFW_PRESS,

                key(GLFW_KEY_LEFT),

                key(GLFW_KEY_RIGHT),

                key(GLFW_KEY_N),

                key(GLFW_KEY_TAB)
            },
            hover_,
            map_.opened()
        );
    }


    // ======================================
    // HUD RENDERING
    // ======================================

    
    void drawMainMenuModern(int w,int h){

        if(w<=0 || h<=0)
            return;

        namespace G=NeonHUD::MainMenuGeometry;

        using Rect=G::Rect;

        NeonHUD::Layout layout(w,h);

        const double s=layout.scale;
        const double ox=layout.x;
        const double oy=layout.y;

        map_.vertices_.clear();
        map_.font_.clear();


        // ==================================
        // COLORS
        // ==================================

        const Color bg{.055f,.085f,.125f};

        const Color normal{.09f,.14f,.19f};

        const Color selected{.085f,.235f,.275f};

        const Color edge{.20f,.28f,.34f};

        const Color accent{.08f,.80f,.90f};

        const Color primary{.035f,.55f,.66f};

        const Color fg{.97f,.98f,1.f};

        const Color mutedText{.76f,.80f,.85f};

        const Color sun{1.f,.76f,.18f};

        const Color moon{.72f,.80f,1.f};


        // ==================================
        // DRAWING HELPERS
        // ==================================

        auto rect=[&](
            double x,double y,
            double rw,double rh,
            Color c
        ){

            map_.rect(
                ox+x*s,
                oy+y*s,
                rw*s,
                rh*s,
                c
            );
        };


        auto rounded=[&](
            Rect r,double radius,Color c
        ){

            radius=std::min(
                radius,
                std::min(r.w,r.h)*.5
            );

            rect(
                r.x,r.y+radius,
                r.w,r.h-2*radius,c
            );

            const double step=radius/16.;

            for(int i=0;i<16;++i){

                const double dy=
                    radius-(i+.5)*step;

                const double inset=
                    radius-std::sqrt(
                        std::max(
                            0.,
                            radius*radius-dy*dy
                        )
                    );

                rect(
                    r.x+inset,
                    r.y+i*step,
                    r.w-2*inset,
                    step+.05,c
                );

                rect(
                    r.x+inset,
                    r.y+r.h-(i+1)*step,
                    r.w-2*inset,
                    step+.05,c
                );
            }
        };


        auto panel=[&](
            Rect r,Color fill,Color stroke
        ){

            rounded(r,9,stroke);

            rounded(
                {
                    r.x+1,r.y+1,
                    r.w-2,r.h-2
                },
                8,fill
            );
        };


        auto text=[&](
            double x,double y,
            const std::string& str,
            double size,Color c,
            bool bold=false
        ){

            map_.font_.add(
                ox+x*s,
                oy+y*s,
                str,size*s,
                c.r,c.g,c.b,bold
            );
        };


        auto center=[&](
            double cx,double y,
            const std::string& str,
            double size,Color c,
            bool bold=false
        ){

            double tw=
                map_.font_.measure(
                    str,size*s,bold
                )/s;

            text(
                cx-tw*.5,y,
                str,size,c,bold
            );
        };


        auto circle=[&](
            double x,double y,
            double r,Color c
        ){

            rounded(
                {x-r,y-r,2*r,2*r},
                r,c
            );
        };


        auto line=[&](
            double x1,double y1,
            double x2,double y2,
            Color c
        ){

            int n=std::max(
                1,int(std::ceil(
                    std::hypot(x2-x1,y2-y1)
                ))
            );

            for(int i=0;i<=n;++i){

                double t=double(i)/n;

                rect(
                    x1+(x2-x1)*t-.8,
                    y1+(y2-y1)*t-.8,
                    1.6,1.6,c
                );
            }
        };


        // ==================================
        // BACKGROUND AND HEADER
        // ==================================

        rect(
            -ox/s,-oy/s,
            double(w)/s,double(h)/s,
            bg
        );

        center(
            480,20,
            "CITY DRIVING SIMULATOR",
            28,fg,true
        );

        center(
            480,83,
            "SELECT ENVIRONMENT",
            14,mutedText
        );


        // ==================================
        // ENVIRONMENT CARDS
        // ==================================

        auto environment=[&](
            Rect r,int id,
            bool active,bool isNight
        ){

            Color fill=active?selected:normal;

            panel(
                r,fill,
                active||hover_==id?accent:edge
            );

            const double x=r.x+r.w*.5;
            const double y=r.y+16;

            if(isNight){

                circle(x,y,8,moon);

                circle(x+4,y-3,7,fill);

                line(
                    x+10,y-7,
                    x+10,y-1,moon
                );

                line(
                    x+7,y-4,
                    x+13,y-4,moon
                );

            }else{

                circle(x,y,5.5,sun);

                circle(x,y,3.5,fill);

                for(int i=0;i<8;++i){

                    double a=
                        i*3.141592653589793/4.;

                    line(
                        x+7.5*std::cos(a),
                        y+7.5*std::sin(a),
                        x+10*std::cos(a),
                        y+10*std::sin(a),
                        sun
                    );
                }
            }

            center(
                x,r.y+32,
                isNight?"Night Mode":"Day Mode",
                17,fg,true
            );
        };

        environment(
            G::day,3,!menu_.night(),false
        );

        environment(
            G::night,4,menu_.night(),true
        );


        // ==================================
        // GAME MODE CARDS
        // ==================================

        center(
            480,174,
            "SELECT GAME MODE",
            14,mutedText
        );


        auto game=[&](
            Rect r,int id,
            const std::string& name,
            const std::string& desc,
            bool active,bool timed
        ){

            Color fill=active?selected:normal;

            panel(
                r,fill,
                active||hover_==id?accent:edge
            );

            const double x=r.x+24;
            const double y=r.y+32;


            if(timed){

                // Stopwatch icon.

                circle(x,y,10,accent);

                circle(x,y,8,fill);

                rect(x-3,y-15,6,2,accent);

                line(x,y-6,x,y,accent);

                line(x,y,x+4,y+2,accent);

            }else{

                // Taxi icon.

                rounded(
                    {x-11,y-4,22,13},
                    3,accent
                );

                rounded(
                    {x-9,y-2,18,9},
                    2,fill
                );

                rounded(
                    {x-8,y-10,16,8},
                    3,accent
                );

                rect(x-6,y-8,12,4,fill);

                rect(x-3,y-13,6,2,accent);

                rect(x-8,y+7,4,5,accent);

                rect(x+4,y+7,4,5,accent);

                circle(x-6,y+2,1.5,accent);

                circle(x+6,y+2,1.5,accent);
            }


            text(
                r.x+49,r.y+12,
                name,18,fg,true
            );

            text(
                r.x+49,r.y+37,
                desc,13.5,mutedText
            );


            // Selected mode check mark.

            if(active){

                double cx=r.x+r.w-20;

                double cy=r.y+r.h*.5;

                circle(cx,cy,8,accent);

                circle(cx,cy,6.5,fill);

                line(
                    cx-3,cy,
                    cx-1,cy+3,accent
                );

                line(
                    cx-1,cy+3,
                    cx+4,cy-3,accent
                );
            }
        };


        game(
            G::taxi,5,
            "Taxi Career",
            "Complete Two Passenger Rides.",
            !menu_.timeChallenge(),false
        );

        game(
            G::challenge,6,
            "Time Challenge",
            "Reach Your Destination Within 1 Minute.",
            menu_.timeChallenge(),true
        );


        // ==================================
        // ACTION BUTTONS
        // ==================================

        auto button=[&](
            Rect r,int id,
            const std::string& label,
            bool mainAction
        ){

            Color fill=mainAction?primary:normal;

            if(hover_==id){

                fill=mainAction

                    ?Color{.07f,.65f,.76f}

                    :Color{.13f,.20f,.26f};
            }

            Color stroke=
                mainAction ||
                hover_==id ||
                menu_.selected()==id

                    ?accent:normal;

            panel(r,fill,stroke);

            center(
                r.x+r.w*.5,
                r.y+13,
                label,17,fg,mainAction
            );
        };


        button(
            G::start,0,"START GAME",true
        );

        button(
            G::controls,1,"CONTROLS",false
        );

        button(
            G::quit,2,"QUIT GAME",false
        );


        center(
            480,514,
            "Left/Right: Environment | Tab: Game Mode | Enter: Select",
            10,mutedText
        );


        // ==================================
        // RENDER MENU
        // ==================================

        map_.flush(
            {0,0,double(w),double(h)},
            w,h
        );

        map_.font_.flush(
            w,h,0,0,w,h
        );
    }

void drawResult(

        int w,int h,

        bool success,

        const std::string& reason

    ){

        if(w<=0||h<=0)
            return;


        NeonHUD::Layout l(w,h);

        const double s=l.scale;

        const double x=l.x+280*s;

        const double y=l.y+200*s;


        map_.vertices_.clear();

        map_.font_.clear();


        // Rounded result panel.

        auto roundedPanel=[&](

            double x,double y,

            double w,double h,

            double radius,

            Color c

        ){

            map_.rect(

                x,y+radius,w,

                h-2*radius,c
            );


            for(int i=0;i<24;++i){

                double t=(i+.5)/24.;

                double offset=

                    radius-

                    std::sqrt(

                        std::max(

                            0.,

                            radius*radius-

                            radius*radius*(1-t)*(1-t)
                        )
                    );


                double step=radius/24.;


                map_.rect(

                    x+offset,y+i*step,

                    w-2*offset,step+.1,c
                );


                map_.rect(

                    x+offset,y+h-(i+1)*step,

                    w-2*offset,step+.1,c
                );
            }
        };


        roundedPanel(

            x,y,400*s,140*s,12*s,

            {.19f,.27f,.33f}
        );


        roundedPanel(

            x+s,y+s,398*s,138*s,11*s,

            {.045f,.075f,.105f}
        );


        const std::string title=

            success

                ?"MISSION COMPLETED"

                :"MISSION FAILED";


        auto centered=[&](

            const std::string& str,

            double dy,double size,

            Color c,bool bold

        ){

            const double fs=size*s;

            double tw=

                map_.font_.measure(

                    str,fs,bold
                );


            map_.font_.add(

                x+(400*s-tw)/2,

                y+dy*s,

                str,fs,

                c.r,c.g,c.b,

                bold
            );
        };


        const Color resultColor=

            success

                ?Color{.25f,.90f,.54f}

                :Color{1.f,.28f,.27f};


        centered(

            success?"SUCCESS":"FAILED",

            18,15,resultColor,true
        );


        centered(

            title,

            49,25,resultColor,true
        );


        centered(

            reason,

            99,15,white,false
        );


        map_.flush(

            {0,0,double(w),double(h)},

            w,h
        );


        map_.font_.flush(w,h,0,0,w,h);
    }


    void draw(
        int w,int h,
        const NeonHUD::Telemetry& t,
        bool firstPerson=false
    ){

        if(menu_.page()==Page::Main){

            drawMainMenuModern(w,h);

            return;
        }



        if(w<=0||h<=0)
            return;

        NeonHUD::Layout l(w,h);

        double s=l.scale;
        double ox=l.x;
        double oy=l.y;

        map_.vertices_.clear();
        map_.font_.clear();


        auto box=[&](
            double x,double y,
            double a,double b,Color c
        ){

            map_.rect(
                ox+x*s,oy+y*s,
                a*s,b*s,c
            );
        };


        auto rounded=[&](
            double x,double y,
            double a,double b,
            double radius,Color c
        ){

            if(a<=0||b<=0)
                return;

            double r=std::min({
                radius,a/2,b/2
            });

            box(x+r,y,a-2*r,b,c);

            box(x,y+r,a,b-2*r,c);

            for(double xx:{x+r,x+a-r})
            for(double yy:{y+r,y+b-r}){

                map_.disk(
                    {ox+xx*s,oy+yy*s},
                    r*s,c
                );
            }
        };


        auto text=[&](
            double x,double y,
            const std::string& str,
            double size,Color c,
            bool bold=false
        ){

            map_.font_.add(
                ox+x*s,oy+y*s,
                str,size*s,
                c.r,c.g,c.b,bold
            );
        };


        auto width=[](
            const std::string& str,
            double size,bool bold=false
        ){

            return NeonHUD::SmoothText::measure(
                str,size,bold
            );
        };


        auto right=[&](
            double x,double y,
            const std::string& str,
            double size,Color c,
            bool bold=false
        ){

            text(
                x-width(str,size,bold),
                y,str,size,c,bold
            );
        };


        auto center=[&](
            double y,
            const std::string& str,
            double size,Color c,
            bool bold=false
        ){

            text(
                480-width(str,size,bold)/2,
                y,str,size,c,bold
            );
        };


        auto card=[&](
            double x,double y,
            double a,double b
        ){

            rounded(x,y,a,b,6,border);

            rounded(
                x+.6,y+.6,
                a-1.2,b-1.2,
                5.4,panel
            );
        };


        auto button=[&](
            int i,double y,
            const std::string& label
        ){

            bool active=
                i==menu_.selected()||
                i==hover_;

            rounded(
                330,y,300,42,6,
                active?cyan:border
            );

            rounded(
                331,y+1,298,40,5,

                active
                    ?Color{.10f,.24f,.31f}
                    :panel
            );

            center(
                y+11,label,
                16,white,true
            );
        };


        // ==================================
        // MAIN AND PAUSE MENUS
        // ==================================

        if(!playing()){

            map_.rect(0,0,w,h,base);

            box(0,0,960,4,cyan);

            center(
                60,"NEONDRIVE",
                42,white,true
            );

            center(
                114,
                "CITY DRIVING SIMULATOR",
                17,cyan
            );


            if(menu_.page()==Page::Controls){

                card(260,155,440,270);

                center(
                    170,"CONTROLS",
                    24,white,true
                );

                const char* rows[]={

                    "W - Accelerate",
                    "S - Brake or reverse",
                    "A / D - Steer",
                    "Space - Brake and hold",
                    "M - City map",
                    "1 to 5 - Camera",
                    "R - Reset camera",
                    "Esc - Pause or close map"
                };

                for(int i=0;i<8;++i){

                    text(
                        286,208+i*24,
                        rows[i],15,muted
                    );
                }

                

                text(

                    286,400,

                    "N - Switch day / night",

                    15,muted
                );

                button(0,442,"Back");

            }else{

                center(
                    150,
                    menu_.page()==Page::Main
                        ?"MAIN MENU"
                        :"GAME PAUSED",
                    22,gold,true
                );

                auto modeButton=[&](

                    int i,

                    double x,

                    const std::string& label,

                    bool selected

                ){

                    rounded(

                        x,190,145,30,5,

                        (selected||hover_==i)
                            ?cyan:border
                    );

                    rounded(

                        x+1,191,143,28,4,

                        selected
                            ?Color{.10f,.24f,.31f}
                            :panel
                    );

                    text(

                        x+(145-width(label,13,true))/2,

                        197,

                        label,13,

                        selected?cyan:white,

                        true
                    );
                };


                modeButton(

                    3,330,"Day mode",

                    !menu_.night()
                );

                modeButton(

                    4,485,"Night mode",

                    menu_.night()
                );

                button(
                    0,230,

                    menu_.page()==Page::Main
                        ?"START"
                        :"RESUME"
                );

                button(1,288,"CONTROLS");
                button(2,346,"QUIT GAME");

                if(menu_.page()==Page::Main){

                    auto gameButton=[&](

                        int id,

                        double x,

                        const std::string& name,

                        bool selected

                    ){

                        rounded(

                            x,400,145,30,5,

                            selected||hover_==id

                                ?cyan:border
                        );


                        rounded(

                            x+1,401,143,28,4,

                            selected

                                ?Color{.10f,.24f,.31f}

                                :panel
                        );


                        text(

                            x+(145-width(name,13,true))/2,

                            407,

                            name,13,

                            selected?cyan:white,

                            true
                        );
                    };


                    gameButton(

                        5,330,"Taxi Career",

                        !menu_.timeChallenge()
                    );


                    gameButton(

                        6,485,"Time Challenge",

                        menu_.timeChallenge()
                    );
                }


                center(
                    440,
                    menu_.page()==Page::Main

                        ?"Left/Right: sky | Tab: game mode"

                        :"Left/Right: environment",
                    14,muted
                );
            }


        // ==================================
        // COMPACT DRIVING HUD
        // ==================================

        }else{

            ox=w-960*s;
            oy=h-540*s;


            Color hc=
                t.health>50?green:
                t.health>20?gold:red;


            const double healthY=
                firstPerson?496:493;


            // First-person: 156 x 40.
            // External cameras: 156 x 82.

            card(
                792,
                firstPerson?488:446,
                156,
                firstPerson?40:82
            );


            // ==============================
            // EXTERNAL CAMERA INFORMATION
            // ==============================

            if(!firstPerson){

                const auto speed=
                    std::to_string(t.kmh());

                text(
                    802,452,
                    speed,27,white,true
                );

                text(
                    806+width(speed,27,true),
                    467,"km/h",
                    11,muted
                );

                right(
                    938,457,
                    std::string(1,t.gear),
                    19,cyan,true
                );

                if(t.braking){

                    text(
                        802,480,
                        "Braking",10,gold
                    );
                }
            }


            // ==============================
            // VEHICLE HEALTH
            // ALWAYS VISIBLE
            // ==============================

            text(
                802,healthY,
                "Health",12,white
            );

            right(
                938,healthY,

                std::to_string(
                    int(std::ceil(t.health))
                )+"%",

                12,hc
            );

            rounded(
                802,healthY+19,
                136,5,2.5,border
            );

            rounded(
                802,healthY+19,
                136*t.healthFraction(),
                5,2.5,hc
            );


            // ==============================
            // COMPACT PASSENGER MISSION
            // ==============================

            oy=0;

            card(
                772,12,176,
                t.mission?78:55
            );

            text(
                782,19,

                t.sessionActive

                    ?(t.timeChallenge

                        ?"Time Challenge"

                        :"Taxi Career")

                    :(t.mission

                        ?"Passenger mission"

                        :"Free drive"),

                11,muted
            );


            // Convert internal status labels
            // into clean, readable UI text.

            std::string status=t.status;

            auto friendly=[&](
                const std::string& key,
                const std::string& label
            ){

                if(status==key){

                    status=label;

                    return true;
                }

                if(status.rfind(key+" ",0)==0){

                    auto tail=
                        status.substr(key.size()+1);

                    if(
                        tail.size()>2 &&
                        tail.substr(tail.size()-2)==" M"
                    ){

                        tail.replace(
                            tail.size()-2,2," m"
                        );
                    }

                    status=
                        label+" \xc2\xb7 "+tail;

                    return true;
                }

                return false;
            };


            if(
                !friendly("PICKUP","Pickup") &&
                !friendly("DROPOFF","Drop-off")
            ){

                if(status=="STOP PICKUP")
                    status="Stop for pickup";

                else if(status=="STOP DROPOFF")
                    status="Stop for drop-off";

                else if(status=="MOVE TO CURB")
                    status="Move to curb";

                else if(status=="FINDING RIDE")
                    status="Finding ride";

                else if(status=="RIDE COMPLETE")
                    status="Ride complete";

                else if(status=="WAIT RESPAWN")
                    status="Waiting for respawn";

                else if(status=="FREE DRIVE")
                    status="Set destination (M)";
            }


            // Fit longer text without overflow.

            double statusSize=std::min(
                15.,
                15.*156/
                std::max(
                    1.,width(status,15,true)
                )
            );

            text(
                782,34,
                status,statusSize,
                cyan,true
            );


            if(t.mission){

                auto rides=

                    t.timeChallenge

                        ?"Time: "+t.countdown

                        :"Rides: "+std::to_string(t.rides)+

                            (t.sessionActive?"/2":"");

                auto cancel=

                    t.sessionActive

                        ?std::string("")

                        :"Cancelled: "+
                            std::to_string(t.cancelled);


                double fs=std::min(
                    10.5,

                    10.5*148/
                    std::max(
                        1.,
                        width(rides,10.5)+
                        width(cancel,10.5)
                    )
                );

                text(
                    782,56,
                    rides,fs,white
                );

                right(
                    938,56,
                    cancel,fs,muted
                );


                rounded(
                    782,77,
                    156,3,1.5,border
                );

                rounded(
                    782,77,
                    156*t.progress(),
                    3,1.5,green
                );
            }


            // ==============================
            // RESPAWN OVERLAY
            // ==============================

            if(t.destroyed){

                ox=l.x;
                oy=l.y;

                card(300,195,360,102);

                center(
                    210,
                    "Vehicle destroyed",
                    24,red,true
                );

                center(
                    252,

                    t.remaining()>0
                        ?"Respawn in "+
                         std::to_string(t.remaining())+" s"

                        :"Waiting for clear spawn",

                    16,white
                );
            }
        }


        // Draw panels, then smooth text.

        map_.flush(
            {0,0,double(w),double(h)},
            w,h
        );

        map_.font_.flush(
            w,h,0,0,w,h
        );
    }
};

}

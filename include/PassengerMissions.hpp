#pragma once

// =====================================
// NEONDRIVE MODULE: PassengerMissions.hpp
// =====================================


// =====================================
// COMPONENT: PassengerMissions.hpp
// =====================================


#include "Navigation.hpp"
#include "VehiclePhysics.hpp"

#include <random>
#include <cstdint>

namespace Passenger {

using RoadGraph::Point;
using RoadGraph::norm;

struct Stop {
    Point road, car, person;
    double yaw;
};

enum class Stage {
    Searching,
    Pickup,
    Dropoff,
    Exiting
};

class System {

    CityNav::Navigator& nav_;

    std::vector<Stop> stops_;

    std::mt19937 rng_;

    Stage stage_=Stage::Searching;

    int target_=-1;

    double hold_=0, exitTime_=0;

    unsigned completed_=0, cancelled_=0;

    bool wasDead_=false;


    // ======================================
    // RANDOM REACHABLE DESTINATION SELECTION
    // ======================================

    int choose(
        Point from,double preferred,int exclude
    ){

        std::vector<int> good,fallback;

        for(int i=0;i<int(stops_.size());++i){

            if(i==exclude ||
               norm(stops_[i].car-from)<30)
                continue;

            auto s=nav_.network.snap(
                stops_[i].road
            );

            if(s.edge<0 ||
               nav_.network.edges[s.edge].closed)
                continue;

            auto route=nav_.network.solve(
                from,stops_[i].road
            );

            if(!route.valid || route.length<30)
                continue;

            fallback.push_back(i);

            if(route.length>=preferred)
                good.push_back(i);
        }

        const auto& options=
            good.empty()?fallback:good;

        if(options.empty())
            return -1;

        return options[
            std::uniform_int_distribution<std::size_t>(
                0,options.size()-1
            )(rng_)
        ];
    }


    bool assign(
        Point player,Stage next,double distance
    ){

        int i=choose(player,distance,target_);

        if(i<0 ||
           !nav_.setDestination(
               stops_[i].road,player
           ))
            return false;

        target_=i;
        stage_=next;
        hold_=0;

        return true;
    }


public:

    static constexpr double stopRadius=3.0;
    static constexpr double stopSpeed=.35;
    static constexpr double dwell=1.5;


    // ======================================
    // GENERATE VALID ROADSIDE STOPS
    // ======================================

    System(
        const RoadGraph::Graph& graph,
        CityNav::Navigator& nav,
        std::uint32_t seed=std::random_device{}()
    ):nav_(nav),rng_(seed){

        for(const auto& lane:graph.lanes){

            if(lane.rank!=1 ||
               !graph.nodes[lane.from].junction ||
               !graph.nodes[lane.to].junction ||
               lane.length<12)
                continue;

            for(double t:{.35,.65}){

                Point car=
                    lane.start+
                    (lane.end-lane.start)*t;

                Point side=
                    RoadGraph::left(lane.direction);

                Point road=
                    car-side*(1.5*CityLayout::laneWidth);

                Point person=
                    road+side*(
                        CityLayout::roadHalfWidth+1.0
                    );

                double yaw=std::atan2(
                    lane.direction.x,
                    lane.direction.z
                );

                if(!VehiclePhysics::clear(
                    {car.x,car.z,yaw},
                    false,.15,true
                ))
                    continue;

                bool clear=true;

                for(auto& b:CityLayout::solids){

                    if(
                        std::abs(person.x-b.x)<b.hx+.45 &&
                        std::abs(person.z-b.z)<b.hz+.45
                    )
                        clear=false;
                }

                if(clear)
                    stops_.push_back({
                        road,car,person,yaw
                    });
            }
        }
    }


    const std::vector<Stop>& stops()const{
        return stops_;
    }

    const Stop* target()const{

        return target_>=0 &&
               stage_!=Stage::Searching
            ? &stops_[target_]
            : nullptr;
    }

    const Stop* visiblePerson()const{

        return !wasDead_ &&
            (
                stage_==Stage::Pickup ||
                stage_==Stage::Exiting
            )
            ? target()
            : nullptr;
    }

    Stage stage()const{
        return stage_;
    }

    unsigned completed()const{
        return completed_;
    }

    unsigned cancelled()const{
        return cancelled_;
    }

    double hold()const{
        return hold_;
    }


    // Require the actual roadside stopping
    // position, not merely the road centerline.

    bool nearStop(Point p)const{

        const auto* s=target();

        if(!s || norm(p-s->car)>stopRadius)
            return false;

        Point side=
            (s->person-s->road)*
            (1.0/norm(s->person-s->road));

        double lateral=
            RoadGraph::dot(p-s->road,side);

        return lateral>=2.25 &&
               lateral<=6.0;
    }


    // ======================================
    // MISSION STATUS
    // ======================================

    const char* label(Point p)const{

        if(wasDead_)
            return "WAIT RESPAWN";

        if(stage_==Stage::Searching)
            return "FINDING RIDE";

        if(stage_==Stage::Exiting)
            return "RIDE COMPLETE";

        if(nearStop(p))
            return stage_==Stage::Pickup
                ? "STOP PICKUP"
                : "STOP DROPOFF";

        if(target() &&
           norm(p-target()->road)<=10)
            return "MOVE TO CURB";

        return stage_==Stage::Pickup
            ? "PICKUP"
            : "DROPOFF";
    }


    // ======================================
    // CONTINUOUS MISSION STATE MACHINE
    // ======================================

    void update(
        double dt,
        Point player,
        double speed,
        bool destroyed
    ){

        if(!std::isfinite(dt) ||
           dt<=0 || dt>.1 ||
           !std::isfinite(player.x) ||
           !std::isfinite(player.z) ||
           !std::isfinite(speed))
            return;


        // Cancel mission on vehicle destruction.

        if(destroyed){

            if(!wasDead_){

                if(stage_==Stage::Pickup ||
                   stage_==Stage::Dropoff)
                    ++cancelled_;

                nav_.clear();

                stage_=Stage::Searching;

                target_=-1;

                hold_=exitTime_=0;
            }

            wasDead_=true;

            return;
        }

        wasDead_=false;


        // Select a new passenger.

        if(stage_==Stage::Searching){

            assign(player,Stage::Pickup,90);

            return;
        }


        // Passenger remains visible briefly
        // after exiting the vehicle.

        if(stage_==Stage::Exiting){

            exitTime_+=dt;

            if(exitTime_>=2.0){

                stage_=Stage::Searching;

                assign(player,Stage::Pickup,90);
            }

            return;
        }


        // Update the navigation route.

        nav_.update(player,dt);


        // Require continuous stationary dwell.

        if(!nearStop(player) ||
           std::abs(speed)>stopSpeed){

            hold_=0;

            return;
        }

        hold_+=dt;

        if(hold_+1e-9<dwell)
            return;


        // Board passenger and assign destination.

        if(stage_==Stage::Pickup){

            if(!assign(
                player,Stage::Dropoff,120
            ))
                hold_=dwell;

        }else{

            // Drop off passenger.

            ++completed_;

            stage_=Stage::Exiting;

            hold_=exitTime_=0;

            nav_.clear();
        }
    }
};

} // namespace Passenger


// =====================================
// COMPONENT: PassengerRenderer.hpp
// =====================================


// Integrated dependency: PassengerMissions.hpp
#include "VehicleModel.hpp"

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace Passenger {

class Renderer {

    Model model_;

    glm::mat4 normalization_{1.0f};

    float yawOffset_=0.0f;


    // OPTIONAL MODEL ORIENTATION CORRECTION

    static float readYawOffset() {

        const char* value=
            std::getenv("NEONDRIVE_PASSENGER_YAW");

        if(!value)
            return 0.0f;

        char* end=nullptr;

        const float degrees=
            std::strtof(value,&end);

        if(end==value ||
           *end!='\0' ||
           !std::isfinite(degrees))

            throw std::runtime_error(
                "Invalid NEONDRIVE_PASSENGER_YAW"
            );

        return std::fmod(degrees,360.0f)*
            float(RoadGraph::pi/180.0);
    }

public:

    // LOAD HUMAN GLB ONCE

    explicit Renderer(const std::string& path)
        :model_(path),
         yawOffset_(readYawOffset()) {

        const glm::vec3 dimensions=
            model_.getOriginalDimensions();

        const float horizontalSize=
            std::max(
                dimensions.x,
                dimensions.z
            );

        constexpr float targetHeight=1.76f;

        if(!std::isfinite(dimensions.x) ||
           !std::isfinite(dimensions.y) ||
           !std::isfinite(dimensions.z) ||
           horizontalSize<=0.000001f ||
           dimensions.y<=horizontalSize)

            throw std::runtime_error(
                "Passenger GLB must be an upright Y-up model"
            );


        // Normalize human height while preserving
        // proportions and placing feet at ground level.

        normalization_=
            model_.getNormalizationMatrix(
                horizontalSize*
                targetHeight/dimensions.y
            );

        std::cout
            << "PASSENGER GLB: " << path
            << " | meshes=" << model_.getMeshCount()
            << " | height_m=" << targetHeight
            << std::endl;
    }


    // RENDER PASSENGER USING EXISTING PBR ENGINE

    void draw(
        const Shader& shader,
        const Stop& stop,
        const glm::vec3& cameraPosition
    ) const {

        const auto direction=
            stop.road-stop.person;

        const float yaw=
            float(
                std::atan2(
                    direction.x,
                    direction.z
                )
            )+yawOffset_;


        // Place passenger on the sidewalk.

        auto root=glm::translate(
            glm::mat4(1.0f),
            glm::vec3(
                float(stop.person.x),
                .005f,
                float(stop.person.z)
            )
        );


        // Rotate passenger toward the road.

        root=glm::rotate(
            root,
            yaw,
            glm::vec3(0,1,0)
        )*normalization_;


        // Render original GLB materials.

        shader.use();

        shader.setBool(
            "uContactEnabled",false
        );

        model_.draw(
            shader,
            root,
            cameraPosition
        );
    }
};

} // namespace Passenger

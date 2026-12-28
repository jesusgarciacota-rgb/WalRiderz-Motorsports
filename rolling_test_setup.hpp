#pragma once
#include "session.hpp"

namespace walriderz::test {
inline void resetRollingSuspension(Session& session){
    const Car& car=session.car;
    auto& suspension=session.suspension;
    suspension.reset(Suspension::sample(car));
    // Estimate the vertical speed of the contact plane at the chassis origin.
    // Use a symmetric sample with brake input not yet applied.
    Car ahead=car, behind=car;
    constexpr double h=Car::dt*.5;
    const double dx=car.u*std::cos(car.yaw)-car.v*std::sin(car.yaw);
    const double dy=car.u*std::sin(car.yaw)+car.v*std::cos(car.yaw);
    ahead.x+=h*dx; ahead.y+=h*dy; ahead.yaw+=h*car.r;
    behind.x-=h*dx; behind.y-=h*dy; behind.yaw-=h*car.r;
    const auto centerHeight=[](const Car& c){
        const auto z=Suspension::sample(c);
        return (Car::lr*(z[0]+z[1])+Car::lf*(z[2]+z[3]))/(2.*(Car::lf+Car::lr));
    };
    suspension.vy=(centerHeight(ahead)-centerHeight(behind))/(2.*h);
}
}

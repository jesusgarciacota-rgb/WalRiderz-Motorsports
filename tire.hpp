#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace walriderz {
struct TireContact { double load{}, mu{}; };
struct TireForce { double longitudinal{}, lateral{}, limit{}; };
using TireContacts=std::array<TireContact,4>;
inline TireForce tireForce(TireContact contact,double longitudinal,double lateral){
    constexpr double reference=3500., exponent=.90;
    if(contact.load<=0. || contact.mu<=0.)return {};
    const double limit=contact.mu*reference*std::pow(contact.load/reference,exponent);
    const double requested=std::hypot(longitudinal,lateral);
    const double scale=requested>limit?limit/requested:1.;
    return {longitudinal*scale,lateral*scale,limit};
}
// Reserve lateral capacity when the tire is asked to turn while braking.
inline TireForce modulatedBrake(TireContact contact,double longitudinal,double lateral){
    if(longitudinal>=0.)return tireForce(contact,longitudinal,lateral);
    const double limit=tireForce(contact,0.,0.).limit;
    if(limit<=0.)return {};
    const double reserve=std::min(std::abs(lateral),.25*limit);
    const auto remaining=[limit](double force){return std::sqrt(std::max(0.,(limit-force)*(limit+force)));};
    const double brake=std::min(-longitudinal,remaining(reserve));
    return {-brake,std::clamp(lateral,-remaining(brake),remaining(brake)),limit};
}
}

#pragma once
#include "automatic_toggle.hpp"
namespace robot::toggle_auto {
#ifndef VALKYRIE_ALLIANCE
#define VALKYRIE_ALLIANCE 0
#endif
static_assert(VALKYRIE_ALLIANCE>=0&&VALKYRIE_ALLIANCE<=2);
inline constexpr Color target=static_cast<Color>(VALKYRIE_ALLIANCE);
inline constexpr int optical_port=18;
constexpr bool portMapValid(){constexpr int ports[]{2,3,4,6,5,7,8,9,10,11,12,13,14,15,16,17,optical_port,19,20};for(unsigned i=0;i<19;++i){if(ports[i]<1||ports[i]>21)return false;for(unsigned j=0;j<i;++j)if(ports[i]==ports[j])return false;}return true;}
static_assert(portMapValid(),"Active and reserved Smart Port collision");
inline constexpr Config config{}; // No physical qualification or direction invented.
struct Classification {bool calibrated=false;double red_low=NAN,red_high=NAN,blue_low=NAN,blue_high=NAN,saturation=NAN;int proximity=256;};
inline constexpr Classification classification{};
inline constexpr int led_pwm=0; // Passive default; qualify illumination before enabling.
inline constexpr double integration_ms=20; // API sampling configuration, not color qualification.
inline bool hueIn(double h,double a,double b){return a<=b?h>=a&&h<=b:h>=a||h<=b;}
inline Color classify(const Classification& c,double h,double s,int p){
 if(!c.calibrated||!std::isfinite(h)||h<0||h>=360||!std::isfinite(s)||s<0||s>1||p<0||p>255||s<c.saturation||p<c.proximity)return Color::unknown;
 if(!std::isfinite(c.red_low)||!std::isfinite(c.red_high)||!std::isfinite(c.blue_low)||!std::isfinite(c.blue_high)||!std::isfinite(c.saturation))return Color::unknown;
 const bool red=hueIn(h,c.red_low,c.red_high),blue=hueIn(h,c.blue_low,c.blue_high);
 return red==blue?Color::unknown:red?Color::red:Color::blue;
}
int driverCommand(unsigned now,bool driver,bool autonomous,bool manual);
struct Diagnostic{unsigned timestamp=0;double hue=NAN,saturation=NAN;int proximity=-1,color=0,error=0,state=0,command=0;bool valid=false;};
Diagnostic diagnostic(); // caller holds the existing mechanism mutex
void printDiagnostic(Diagnostic); // recorder task, outside output locks
void cancel();
const char* allianceName();
}

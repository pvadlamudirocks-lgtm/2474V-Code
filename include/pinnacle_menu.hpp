#pragma once
#include <cstddef>
namespace robot::pinnacle {
enum class MenuAction {none,help,mode,distance,cancel,retry,invalid,guided,free,undo,review,reset,raw};
struct MenuCommand {MenuAction action=MenuAction::none;unsigned session=0;int value=0,sensor=0;};
// Colon-prefixed, bounded lines. No allocation or robot commands.
class CalibrationMenu {
 char line_[48]{};std::size_t size_=0;unsigned session_=0;bool collecting_=false,overflow_=false;
public:
 bool collecting()const{return collecting_;}
 bool pending()const{return size_||collecting_;}
 MenuCommand feed(char,unsigned session,bool standalone_calibration);
};
}

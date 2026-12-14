#include "pinnacle_menu.hpp"
#include <cstdio>
#include <cstring>
namespace robot::pinnacle {
MenuCommand CalibrationMenu::feed(char key,unsigned session,bool allowed){
 if(!allowed||!session||session!=session_){collecting_=false;overflow_=false;size_=0;session_=allowed?session:0;}
 if(!allowed||!session)return {};
 if(key==':'&&!collecting_){collecting_=true;size_=0;overflow_=false;return {};}
 if(!collecting_)return {};
 if(key!='\n'&&key!='\r'){
  if(size_+1<sizeof(line_))line_[size_++]=key;else overflow_=true;
  return {};
 }
 collecting_=false;line_[size_]=0;size_=0;MenuCommand result{MenuAction::invalid,session};
 if(overflow_)return result;
 if(!std::strcmp(line_,"menu"))result.action=MenuAction::help;
 else if(!std::strcmp(line_,"guided"))result.action=MenuAction::guided;
 else if(!std::strcmp(line_,"free"))result.action=MenuAction::free;
 else if(!std::strcmp(line_,"undo"))result.action=MenuAction::undo;
 else if(!std::strcmp(line_,"review"))result.action=MenuAction::review;
 else if(!std::strcmp(line_,"reset"))result.action=MenuAction::reset;
 else if(!std::strcmp(line_,"raw=1")){result.action=MenuAction::raw;result.value=1;}
 else if(!std::strcmp(line_,"raw=0")){result.action=MenuAction::raw;result.value=0;}
 else if(!std::strcmp(line_,"cancel"))result.action=MenuAction::cancel;
 else if(!std::strcmp(line_,"retry"))result.action=MenuAction::retry;
 else {int mode=0,sensor=0,mm=0;char extra=0;
  if(std::sscanf(line_,"mode=%d%c",&mode,&extra)==1&&mode>=0&&mode<=16){result.action=MenuAction::mode;result.value=mode;}
  else if(std::sscanf(line_,"distance=%d,%d%c",&sensor,&mm,&extra)==2&&sensor>=0&&sensor<3&&mm>=20&&mm<=2000){result.action=MenuAction::distance;result.sensor=sensor;result.value=mm;}
 }
 return result;
}
}

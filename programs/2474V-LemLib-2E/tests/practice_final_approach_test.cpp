#include "practice_final_approach.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace robot::auton;
int main(){
 const Pose t{14.715f,13.669f,77.70f};
 const Pose stage{8.852f,12.391f,77.70f};
 auto o=finalApproachOutput(stage,t);assert(o.valid&&!o.arrived&&o.left>=39&&o.right>=39);
 o=finalApproachOutput({0,0,0},{0,1,0});assert(o.valid&&o.left==17&&o.right==17);
 o=finalApproachOutput({0,0,0},{0,.6f,0});assert(o.valid&&o.arrived&&!o.left&&!o.right);
 o=finalApproachOutput({0,0,0},{.5f,3,0});assert(o.valid&&o.left>o.right);
 o=finalApproachOutput({0,0,0},{-.5f,3,0});assert(o.valid&&o.left<o.right);
 o=finalApproachOutput({0,.7f,0},{0,0,0});assert(o.valid&&o.left<0&&o.right<0);
 assert(!finalApproachOutput({0,0,0},{0,9,0}).valid);
 assert(!finalApproachOutput({0,0,0},{2,3,0}).valid);
 assert(!finalApproachOutput({0,0,30},{0,3,0}).valid);
 assert(!finalApproachOutput({0,1,0},{0,0,0}).valid);
 assert(!finalApproachOutput({0,0,0},{1,0,0}).valid);
 assert(!finalApproachOutput({NAN,0,0},{0,3,0}).valid);
 assert(finalApproachAccepted({0,.74f,359},{0,0,0}));
 assert(!finalApproachAccepted({14.402f,12.754f,78.77f},t));
 assert(finalApproachAccepted({0,0,4},{0,0,0}));
 assert(!finalApproachAccepted({0,0,4.1f},{0,0,0}));
 assert(finalApproachAccepted({14.821f,13.839f,80.74f},t));
 o=finalApproachOutput({14.821f,13.839f,80.74f},t);assert(o.valid&&o.arrived);
 o=finalApproachOutput({14.821f,13.839f,80.74f},{15.692f,13.882f,77.70f});assert(o.valid&&!o.arrived&&o.left>0&&o.right>0);
 o=finalApproachOutput({14.0f,13.6f,80.74f},{15.692f,13.882f,77.70f});assert(o.valid&&!o.arrived&&o.left>0&&o.right>0);
 for(float x=-1.2f;x<=1.2f;x+=.1f)for(float y=.3f;y<=8;y+=.1f)for(float h=-20;h<=20;h+=2){
   o=finalApproachOutput({0,0,h},{x,y,0});if(o.valid){assert(std::abs(o.left)<=45&&std::abs(o.right)<=45);}
 }
 std::cout<<"PASS final line capture, directional corrections, corridor, power and invalid-feedback bounds\n";
}

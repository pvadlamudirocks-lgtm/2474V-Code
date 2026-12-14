#include "skills18_route.hpp"
namespace competition_autons {
bool run(){robot::auton::runCompetitionSession(robot::competition::Profile::skills_neutral,skills18::start,skills18::run);return true;}
}

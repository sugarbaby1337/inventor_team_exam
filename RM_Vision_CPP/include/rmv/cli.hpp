#pragma once

#include <string>
#include <vector>

namespace rmv {

int runCli(int argc, char** argv);
int runCli(const std::vector<std::string>& args);

}  // namespace rmv

#include <exception>
#include <iostream>
#include <string>

#include "test_framework.hpp"

int main(int argc, char** argv) {
    const std::string filter = argc > 1 ? argv[1] : "";
    int casesRun = 0;
    for (const auto& test : rmvtest::registry()) {
        if (!filter.empty() && test.name.find(filter) == std::string::npos) {
            continue;
        }
        ++casesRun;
        rmvtest::currentTest() = test.name;
        try {
            test.function();
        } catch (const std::exception& error) {
            rmvtest::recordFailure(__FILE__, __LINE__,
                                   std::string("uncaught exception: ") + error.what());
        } catch (...) {
            rmvtest::recordFailure(__FILE__, __LINE__, "uncaught non-standard exception");
        }
    }
    std::cout << "RM Vision C++ tests: " << casesRun << " test cases, "
              << rmvtest::checkCount() << " checks, " << rmvtest::failureCount()
              << " failed\n";
    return rmvtest::failureCount() == 0 && casesRun > 0 ? 0 : 1;
}

#pragma once

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rmvtest {

struct TestCase {
    std::string name;
    void (*function)();
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

struct Registrar {
    Registrar(const char* name, void (*function)()) { registry().push_back({name, function}); }
};

inline std::string& currentTest() {
    static std::string name;
    return name;
}

inline int& checkCount() {
    static int count = 0;
    return count;
}

inline int& failureCount() {
    static int count = 0;
    return count;
}

inline void recordFailure(const char* file, int line, const std::string& message) {
    ++failureCount();
    std::cerr << "FAIL [" << currentTest() << "] " << file << ":" << line << ": " << message
              << '\n';
}

template <typename A, typename B>
void checkEqual(const A& actual, const B& expected, const char* expression,
                const char* file, int line) {
    ++checkCount();
    if (!(actual == expected)) {
        std::ostringstream message;
        message << expression << " (actual=" << actual << ", expected=" << expected << ")";
        recordFailure(file, line, message.str());
    }
}

template <typename T>
void checkNear(T actual, T expected, T tolerance, const char* expression,
               const char* file, int line) {
    ++checkCount();
    if (!(std::fabs(static_cast<double>(actual) - static_cast<double>(expected)) <=
          static_cast<double>(tolerance))) {
        std::ostringstream message;
        message << expression << " (actual=" << actual << ", expected=" << expected
                << ", tolerance=" << tolerance << ")";
        recordFailure(file, line, message.str());
    }
}

}  // namespace rmvtest

#define TEST_CASE(name)                                                              \
    static void name();                                                              \
    static ::rmvtest::Registrar registrar_##name(#name, name);                      \
    static void name()

#define CHECK(expression)                                                            \
    do {                                                                             \
        ++::rmvtest::checkCount();                                                   \
        if (!(expression)) {                                                         \
            ::rmvtest::recordFailure(__FILE__, __LINE__, #expression);              \
        }                                                                            \
    } while (0)

#define CHECK_EQ(actual, expected)                                                   \
    ::rmvtest::checkEqual((actual), (expected), #actual " == " #expected, __FILE__,  \
                          __LINE__)

#define CHECK_NEAR(actual, expected, tolerance)                                      \
    ::rmvtest::checkNear((actual), (expected), (tolerance),                          \
                         #actual " ~= " #expected, __FILE__, __LINE__)

#define CHECK_THROWS_AS(expression, ExceptionType)                                   \
    do {                                                                             \
        ++::rmvtest::checkCount();                                                   \
        bool caughtExpected = false;                                                 \
        try {                                                                        \
            (void)(expression);                                                      \
        } catch (const ExceptionType&) {                                             \
            caughtExpected = true;                                                   \
        } catch (...) {                                                              \
        }                                                                            \
        if (!caughtExpected) {                                                       \
            ::rmvtest::recordFailure(__FILE__, __LINE__,                             \
                                     "expected exception " #ExceptionType " from " #expression); \
        }                                                                            \
    } while (0)

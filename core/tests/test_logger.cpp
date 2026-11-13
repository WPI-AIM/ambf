#include "afLogger.h"

#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>

struct TemporaryLogDirectory {
    std::string directory;
    std::string file;

    ~TemporaryLogDirectory() {
        if (!file.empty()) std::remove(file.c_str());
        if (!directory.empty()) rmdir(directory.c_str());
    }
};

static std::string currentTime() {
    const std::time_t now = std::time(NULL);
    std::tm localTime;
    char result[32];
    if (!localtime_r(&now, &localTime) ||
        std::strftime(result, sizeof(result), "%Y-%m-%d %H:%M:%S", &localTime) == 0) {
        throw std::runtime_error("could not obtain test time");
    }
    return result;
}

int main() {
    if (setenv("NO_COLOR", "1", 1) != 0) {
        return 1;
    }
    char directory[] = "/tmp/ambf-logger-test-XXXXXX";
    if (!mkdtemp(directory)) {
        std::cerr << "Could not create temporary log directory" << std::endl;
        return 1;
    }
    TemporaryLogDirectory temporary;
    temporary.directory = directory;
    bool failedAsExpected = false;
    try {
        ambf::afLogger::startFileLogging(temporary.directory + "/missing");
    }
    catch (const std::runtime_error&) {
        failedAsExpected = true;
    }
    if (!failedAsExpected) {
        std::cerr << "File logging unexpectedly succeeded in a missing directory" << std::endl;
        return 1;
    }
    temporary.file = ambf::afLogger::startFileLogging(temporary.directory);
    std::ostringstream standardOutput;
    std::ostringstream standardError;
    std::streambuf* oldOutput = std::cout.rdbuf(standardOutput.rdbuf());
    std::streambuf* oldError = std::cerr.rdbuf(standardError.rdbuf());
    const std::string before = currentTime();
    const int debugLine = __LINE__ + 1;
    AF_DEBUG("debug %d", 1);
    const int infoLine = __LINE__ + 1;
    AF_INFO("info %d", 2);
    const int preservedLine = __LINE__ + 1;
    AF_INFO("%s", "INFO! preserved");
    const int warnLine = __LINE__ + 1;
    AF_WARN("warn %d", 3);
    const int errorLine = __LINE__ + 1;
    AF_ERROR("error %d", 4);
    const std::string after = currentTime();
    std::cout.rdbuf(oldOutput);
    std::cerr.rdbuf(oldError);

    const std::regex linePattern(
            "^\\[(DEBUG|INFO|WARN|ERROR)\\] "
            "\\[([0-9]{4}-[0-9]{2}-[0-9]{2} [0-9]{2}:[0-9]{2}:[0-9]{2})\\.[0-9]{3}\\] (.*)$");
    const std::string outputs[] = {standardOutput.str(), standardError.str()};
    const std::string expectedLevels[][3] = {{"DEBUG", "INFO", "INFO"}, {"WARN", "ERROR", ""}};
    const std::string expectedMessages[][3] = {
        {"debug 1", "info 2", "INFO! preserved"}, {"warn 3", "error 4", ""}
    };
    const int expectedLines[][3] = {{debugLine, infoLine, preservedLine}, {warnLine, errorLine, 0}};
    for (int stream = 0; stream < 2; ++stream) {
        std::istringstream lines(outputs[stream]);
        for (int index = 0; index < (stream == 0 ? 3 : 2); ++index) {
            std::string line;
            std::smatch match;
            std::string expectedMessage = expectedMessages[stream][index];
#if defined(AF_LOG_INCLUDE_SOURCE) && AF_LOG_INCLUDE_SOURCE
            expectedMessage = std::string(__FILE__) + ":" +
                    std::to_string(expectedLines[stream][index]) + ": " + expectedMessage;
#else
            (void)expectedLines;
#endif
            if (!std::getline(lines, line) || !std::regex_match(line, match, linePattern) ||
                match[2].str() < before || match[2].str() > after ||
                match[1].str() != expectedLevels[stream][index] ||
                match[3].str() != expectedMessage) {
                std::cerr << "Unexpected log output: " << line << std::endl;
                return 1;
            }
        }
        std::string extra;
        if (std::getline(lines, extra)) {
            std::cerr << "Unexpected additional log output: " << extra << std::endl;
            return 1;
        }
    }
    std::ifstream logFile(temporary.file.c_str());
    std::ostringstream fileContents;
    fileContents << logFile.rdbuf();
    if (!logFile || fileContents.str() != outputs[0] + outputs[1]) {
        std::cerr << "File log does not match console output" << std::endl;
        return 1;
    }
    return 0;
}

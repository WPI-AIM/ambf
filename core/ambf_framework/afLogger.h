//==============================================================================
/*
    Software License Agreement (BSD License)
    Copyright (c) 2019-2026, AMBF

    All rights reserved.

    Redistribution and use in source and binary forms, with or without
    modification, are permitted provided that the following conditions
    are met:

    * Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

    * Redistributions in binary form must reproduce the above
    copyright notice, this list of conditions and the following
    disclaimer in the documentation and/or other materials provided
    with the distribution.

    * Neither the name of authors nor the names of its contributors may
    be used to endorse or promote products derived from this software
    without specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
    "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
    LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
    FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
    COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
    INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
    BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
    LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
    CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
    LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
    ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
    POSSIBILITY OF SUCH DAMAGE.
*/
//==============================================================================

#ifndef AF_LOGGER_H
#define AF_LOGGER_H

#if defined(__GNUC__)
#define AF_LOGGER_PRINTF_FORMAT(a_fmt, a_args) __attribute__((format(printf, a_fmt, a_args)))
#else
#define AF_LOGGER_PRINTF_FORMAT(a_fmt, a_args)
#endif

#include <iostream>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <unistd.h>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ambf {

class afLogger {
public:
    enum class Level {
        Debug,
        Info,
        Warn,
        Error
    };

    static std::string startFileLogging(const std::string& a_directory) {
        State& logger = state();
        std::lock_guard<std::mutex> lock(logger.mutex);
        if (logger.file) {
            throw std::logic_error("afLogger file logging is already enabled");
        }

        std::string time = timestamp();
        for (char& character : time) {
            if (character == ' ') character = '_';
            else if (character == ':') character = '-';
        }
        const std::string path = a_directory + "/ambf_" + time + "_" +
                std::to_string(static_cast<long long>(getpid())) + ".log";
        const int descriptor = open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (descriptor == -1) {
            throw std::runtime_error("cannot create log file " + path + ": " + std::strerror(errno));
        }
        FILE* file = fdopen(descriptor, "w");
        if (!file) {
            const int error = errno;
            close(descriptor);
            throw std::runtime_error("cannot open log file " + path + ": " + std::strerror(error));
        }
        logger.file = file;
        logger.path = path;
        return path;
    }

    AF_LOGGER_PRINTF_FORMAT(4, 5)
    static void logf(Level a_level, const char* a_file, int a_line,
                     const char* a_format, ...) {
        va_list arguments;
        va_start(arguments, a_format);
        va_list sizeArguments;
        va_copy(sizeArguments, arguments);
        const int size = std::vsnprintf(NULL, 0, a_format, sizeArguments);
        va_end(sizeArguments);
        if (size < 0) {
            va_end(arguments);
            throw std::runtime_error("afLogger could not format a message");
        }

        std::vector<char> buffer(static_cast<std::size_t>(size) + 1);
        std::vsnprintf(&buffer[0], buffer.size(), a_format, arguments);
        va_end(arguments);
        write(a_level, a_file, a_line, std::string(&buffer[0], size));
    }

private:
    struct State {
        std::mutex mutex;
        FILE* file = nullptr;
        std::string path;

        ~State() {
            if (file) std::fclose(file);
        }
    };

    static State& state() {
        static State logger;
        return logger;
    }

    static const char* levelName(Level a_level) {
        switch (a_level) {
        case Level::Debug: return "DEBUG";
        case Level::Info: return "INFO";
        case Level::Warn: return "WARN";
        case Level::Error: return "ERROR";
        }
        return "INFO";
    }

    static const char* levelColor(Level a_level) {
        switch (a_level) {
        case Level::Error: return "\033[31m";
        case Level::Warn: return "\033[33m";
        case Level::Info: return "\033[32m";
        case Level::Debug: return "";
        }
        return "";
    }

    // Colors are only used when writing to a terminal and NO_COLOR is not set
    static bool useColor(Level a_level) {
        static const bool noColor = std::getenv("NO_COLOR") != NULL;
        if (noColor) return false;
        const bool toStderr = (a_level == Level::Warn || a_level == Level::Error);
        static const bool stdoutTty = isatty(fileno(stdout)) != 0;
        static const bool stderrTty = isatty(fileno(stderr)) != 0;
        return toStderr ? stderrTty : stdoutTty;
    }

    static std::string timestamp() {
        const std::chrono::system_clock::time_point now = std::chrono::system_clock::now();
        std::chrono::system_clock::time_point seconds =
                std::chrono::time_point_cast<std::chrono::seconds>(now);
        if (seconds > now) {
            seconds -= std::chrono::seconds(1);
        }
        const long long milliseconds =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - seconds).count();
        const std::time_t time = std::chrono::system_clock::to_time_t(seconds);
        std::tm localTime;
        if (!localtime_r(&time, &localTime)) {
            throw std::runtime_error("afLogger could not obtain local time");
        }
        char dateTime[32];
        if (std::strftime(dateTime, sizeof(dateTime), "%Y-%m-%d %H:%M:%S", &localTime) == 0) {
            throw std::runtime_error("afLogger could not format local time");
        }
        char result[40];
        const int length = std::snprintf(result, sizeof(result), "%s.%03lld", dateTime, milliseconds);
        if (length < 0 || static_cast<std::size_t>(length) >= sizeof(result)) {
            throw std::runtime_error("afLogger could not format timestamp");
        }
        return result;
    }

    static void write(Level a_level, const char* a_file, int a_line,
                      const std::string& a_message) {
        State& logger = state();
        std::lock_guard<std::mutex> lock(logger.mutex);
        std::ostream& output = (a_level == Level::Warn || a_level == Level::Error)
                ? std::cerr : std::cout;
        std::string message = a_message;
        while (!message.empty() &&
               (message[message.size() - 1] == '\n' ||
                message[message.size() - 1] == '\r')) {
            message.erase(message.size() - 1);
        }
        std::ostringstream line;
        line << "[" << levelName(a_level) << "] [" << timestamp() << "] ";
        if (a_file) {
            line << a_file << ":" << a_line << ": ";
        }
        line << message;
        const std::string text = line.str();
        const char* color = useColor(a_level) ? levelColor(a_level) : "";
        const char* reset = color[0] ? "\033[0m" : "";
        output << color << text << reset << std::endl;
        if (logger.file) {
            errno = 0;
            if (std::fwrite(text.data(), 1, text.size(), logger.file) != text.size() ||
                std::fputc('\n', logger.file) == EOF || std::fflush(logger.file) != 0) {
                const int error = errno;
                std::cerr << "afLogger: failed to write log file " << logger.path;
                if (error) std::cerr << ": " << std::strerror(error);
                std::cerr << "; file logging disabled" << std::endl;
                std::fclose(logger.file);
                logger.file = nullptr;
            }
        }
    }
};

}

// printf-style logging, e.g. AF_INFO("Loaded %s with %d bodies", name.c_str(), count);
// Compile with -DAF_LOG_INCLUDE_SOURCE=1 to include the source file and line.
#if defined(AF_LOG_INCLUDE_SOURCE) && AF_LOG_INCLUDE_SOURCE
#define AF_LOG_SOURCE __FILE__, __LINE__
#else
#define AF_LOG_SOURCE nullptr, 0
#endif

#define AF_DEBUG(...) ::ambf::afLogger::logf(::ambf::afLogger::Level::Debug, AF_LOG_SOURCE, __VA_ARGS__)
#define AF_INFO(...)  ::ambf::afLogger::logf(::ambf::afLogger::Level::Info, AF_LOG_SOURCE, __VA_ARGS__)
#define AF_WARN(...)  ::ambf::afLogger::logf(::ambf::afLogger::Level::Warn, AF_LOG_SOURCE, __VA_ARGS__)
#define AF_ERROR(...) ::ambf::afLogger::logf(::ambf::afLogger::Level::Error, AF_LOG_SOURCE, __VA_ARGS__)

#endif

// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "Application.h"

#include <chrono>
#include <memory>
#include <string>

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <fmt/format.h>
#include <fmt/ranges.h>
#include <spdlog/cfg/helpers.h>
#include <spdlog/details/os.h>
#include <spdlog/details/registry.h>
#include <spdlog/sinks/dup_filter_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
#ifndef __EMSCRIPTEN__
#include <oneapi/tbb/global_control.h>
#endif

#include "Slice.h"
#ifdef ARCUS
#include "communication/arcus/ArcusCommunication.h" //To connect to Cura using libArcus.
#endif
#include "communication/command_line/CommandLine.h"
#include "communication/emscripten/EmscriptenCommunication.h"
#include "progress/Progress.h"
#include "types/ThreadPool.h"
#include "utils/string.h"

namespace curaengine
{
using namespace progress;
using namespace types;
using namespace types::geometry;
using namespace utils;

Application::Application()
    : instance_uuid_(boost::uuids::to_string(boost::uuids::random_generator()()))
{
    auto dup_sink = std::make_shared<spdlog::sinks::dup_filter_sink_mt>(std::chrono::seconds{ 10 });
    auto base_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    dup_sink->add_sink(base_sink);

    spdlog::default_logger()->sinks()
        = std::vector<std::shared_ptr<spdlog::sinks::sink>>{ dup_sink }; // replace default_logger sinks with the duplicating filtering sink to avoid spamming

    if (auto spdlog_val = spdlog::details::os::getenv("CURAENGINE_LOG_LEVEL"); ! spdlog_val.empty())
    {
        spdlog::cfg::helpers::load_levels(spdlog_val);
    };
}

Application::~Application()
{
    delete thread_pool_;
#ifndef __EMSCRIPTEN__
    delete tbb_controller_;
#endif
}

Application& Application::getInstance()
{
    static Application instance; // Constructs using the default constructor.
    return instance;
}

#ifdef ARCUS
void Application::connect()
{
    std::string ip = "127.0.0.1";
    uint16_t port = 49674;

    // Parse port number from IP address.
    if (argc_ > 2)
    {
        const std::string ip_port(argv_[2]);
        const std::size_t found_pos = ip_port.find(':');
        if (found_pos != std::string::npos)
        {
            ip = ip_port.substr(0, found_pos);
            port = static_cast<uint16_t>(std::stoi(ip_port.substr(found_pos + 1)));
        }
        else
        {
            ip = ip_port;
        }
    }

    int n_threads;

    for (size_t argn = 3; argn < argc_; argn++)
    {
        char* str = argv_[argn];
        if (str[0] == '-')
        {
            for (str++; *str; str++)
            {
                switch (*str)
                {
                case 'v':
                    spdlog::set_level(spdlog::level::debug);
                    break;
                case 'm':
                    str++;
                    n_threads = std::strtol(str, &str, 10);
                    str--;
                    startThreadPool(n_threads);
                    break;
                default:
                    spdlog::error("Unknown option: {}", str);
                    printCall();
                    printHelp();
                    break;
                }
            }
        }
    }

    auto arcus_communication = std::make_shared<communication::arcus::ArcusCommunication>();
    if (! arcus_communication->connect(ip, port))
    {
        spdlog::error("Failed to connect to Cura at {}:{}", ip, port);
        return;
    }
    communication_ = arcus_communication;
}
#endif // ARCUS

void Application::printCall() const
{
    spdlog::error("Command called: {}", *argv_);
}

void Application::printHelp() const
{
    fmt::print("\n");
    fmt::print("usage:\n");
    fmt::print("CuraEngine help\n");
    fmt::print("\tShow this help message\n");
    fmt::print("\n");
#ifdef ARCUS
    fmt::print("CuraEngine connect <host>[:<port>] [-j <settings.def.json>]\n");
    fmt::print("  --connect <host>[:<port>]\n\tConnect to <host> via a command socket, \n\tinstead of passing information via the command line\n");
    fmt::print("  -v\n\tIncrease the verbose level (show log messages).\n");
    fmt::print("  -m<thread_count>\n\tSet the desired number of threads. Supports only a single digit.\n");
    fmt::print("\n");
#endif // ARCUS
    fmt::print("CuraEngine slice [-v] [-p] [-j <settings.json>] [-s <settingkey>=<value>] [-g] [-e<extruder_nr>] [-o <output.gcode>] [-l <model.stl>] [--next]\n");
    fmt::print("  -v\n\tIncrease the verbose level (show log messages).\n");
    fmt::print("  -m<thread_count>\n\tSet the desired number of threads.\n");
    fmt::print("  -p\n\tLog progress information.\n");
    fmt::print("  -d Add definition search paths seperated by a `:` (Unix) or `;` (Windows)\n");
    fmt::print("  -j\n\tLoad settings.def.json file to register all settings and their defaults.\n");
    fmt::print("  -r\n\tLoad a json file containing resolved setting values.\n");
    fmt::print("  -s <setting>=<value>\n\tSet a setting to a value for the last supplied object, \n\textruder train, or general settings.\n");
    fmt::print("  -l <model_file>\n\tLoad an STL model. \n");
    fmt::print("  -g\n\tSwitch setting focus to the current mesh group only.\n\tUsed for one-at-a-time printing.\n");
    fmt::print("  -e<extruder_nr>\n\tSwitch setting focus to the extruder train with the given number.\n");
    fmt::print("  --next\n\tGenerate gcode for the previously supplied mesh group and append that to \n\tthe gcode of further models for one-at-a-time printing.\n");
    fmt::print("  -o <output_file>\n\tSpecify a file to which to write the generated gcode.\n");
    fmt::print("\n");
    fmt::print("The settings are appended to the last supplied object:\n");
    fmt::print(
        "CuraEngine slice [general settings] \n\t-g [current group settings] \n\t-e0 [extruder train 0 settings] \n\t-l obj_inheriting_from_last_extruder_train.stl [object "
        "settings] \n\t--next [next group settings]\n\t... etc.\n");
    fmt::print("\n");
    fmt::print(
        "In order to load machine definitions from custom locations, you need to create the environment variable CURA_ENGINE_SEARCH_PATH, which should contain all search "
        "paths delimited by a (semi-)colon.\n");
    fmt::print("\n");
}

void Application::printHeader() const
{
    fmt::print("\n");
    fmt::print("Cura_SteamEngine version {}\n", CURA_ENGINE_VERSION);

#ifdef DEBUG
    fmt::print("\n");
    fmt::print(" _______   ________  _______   __    __   ______\n");
    fmt::print("/       \\ /        |/       \\ /  |  /  | /      \\\n");
    fmt::print("███████  |████████/ ███████  |██ |  ██ |/██████  |\n");
    fmt::print("██ |  ██ |██ |__    ██ |__██ |██ |  ██ |██ | _██/\n");
    fmt::print("██ |  ██ |██    |   ██    ██< ██ |  ██ |██ |/    |\n");
    fmt::print("██ |  ██ |█████/    ███████  |██ |  ██ |██ |████ |\n");
    fmt::print("██ |__██ |██ |_____ ██ |__██ |██ \\__██ |██ \\__██ |\n");
    fmt::print("██    ██/ ██       |██    ██/ ██    ██/ ██    ██/\n");
    fmt::print("███████/  ████████/ ███████/   ██████/   ██████/\n");
    fmt::print("\n");
    fmt::print(" __       __   ______   _______   ________\n");
    fmt::print("/  \\     /  | /      \\ /       \\ /        |\n");
    fmt::print("██  \\   /██ |/██████  |███████  |████████/\n");
    fmt::print("███  \\ /███ |██ |  ██ |██ |  ██ |██ |__\n");
    fmt::print("████  /████ |██ |  ██ |██ |  ██ |██    |\n");
    fmt::print("██ ██ ██/██ |██ |  ██ |██ |  ██ |█████/\n");
    fmt::print("██ |███/ ██ |██ \\__██ |██ |__██ |██ |_____\n");
    fmt::print("██ | █/  ██ |██    ██/ ██    ██/ ██       |\n");
    fmt::print("██/      ██/  ██████/  ███████/  ████████/\n");
    fmt::print("\n");

    fmt::print("#########################################################\n");
    fmt::print("#########################################################\n");
    fmt::print("## WARNING: This version of CuraEngine has been built  ##\n");
    fmt::print("## in developper mode. This may impact performances,   ##\n");
    fmt::print("## provoke unexpected results or crashes.              ##\n");
    fmt::print("## If you downloaded an official version of CuraEngine ##\n");
    fmt::print("## and see this message, please report the issue.      ##\n");
    fmt::print("#########################################################\n");
    fmt::print("#########################################################\n");
#endif
}

void Application::printLicense() const
{
    fmt::print("\n");
    fmt::print("Copyright (C) 2026 UltiMaker\n");
    fmt::print("\n");
    fmt::print("This program is free software: you can redistribute it and/or modify\n");
    fmt::print("it under the terms of the GNU Affero General Public License as published by\n");
    fmt::print("the Free Software Foundation, either version 3 of the License, or\n");
    fmt::print("(at your option) any later version.\n");
    fmt::print("\n");
    fmt::print("This program is distributed in the hope that it will be useful,\n");
    fmt::print("but WITHOUT ANY WARRANTY; without even the implied warranty of\n");
    fmt::print("MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the\n");
    fmt::print("GNU Affero General Public License for more details.\n");
    fmt::print("\n");
    fmt::print("You should have received a copy of the GNU Affero General Public License\n");
    fmt::print("along with this program.  If not, see <http://www.gnu.org/licenses/>.\n");
}

void Application::slice()
{
    std::vector<std::string> arguments;
    for (size_t argument_index = 0; argument_index < argc_; argument_index++)
    {
        arguments.emplace_back(argv_[argument_index]);
    }
#ifdef __EMSCRIPTEN__
    communication_ = std::make_shared<communication::emscripten::EmscriptenCommunication>(arguments);
#else
    communication_ = std::make_shared<communication::command_line::CommandLine>(arguments);
#endif
}

void Application::run(const size_t argc, char** argv)
{
    argc_ = argc;
    argv_ = argv;

    printHeader();
    printLicense();
    Progress::init();

    if (argc < 2)
    {
        printHelp();
        exit(1);
    }

#ifdef ARCUS
    if (stringcasecompare(argv[1], "connect") == 0)
    {
        connect();
    }
    else
#endif // ARCUS
        if (stringcasecompare(argv[1], "slice") == 0)
        {
            slice();
        }
        else if (utils::stringcasecompare(argv[1], "help") == 0)
        {
            printHelp();
        }
        else
        {
            spdlog::error("Unknown command: {}", argv[1]);
            printCall();
            printHelp();
            exit(1);
        }

    if (! communication_)
    {
        // No communication channel is open any more, so either:
        //- communication failed to connect, or
        //- the engine was called with an unknown command or a command that doesn't connect (like "help").
        // In either case, we don't want to slice.
        exit(0);
    }
    startThreadPool(); // Start the thread pool
    while (communication_->hasSlice())
    {
        communication_->sliceNext();
    }
}

void Application::startThreadPool(int nworkers)
{
    size_t nthreads;
    if (nworkers <= 0)
    {
        if (thread_pool_)
        {
            return; // Keep the previous ThreadPool
        }
        nthreads = std::thread::hardware_concurrency() - 1;
    }
    else
    {
        nthreads = nworkers - 1; // Minus one for the main thread
    }

    // Set the new OneTBB settings controller
#ifndef __EMSCRIPTEN__
    delete tbb_controller_;
    tbb_controller_ = new tbb::global_control(tbb::global_control::max_allowed_parallelism, nthreads + 1);
#endif

    if (thread_pool_ && thread_pool_->thread_count() == nthreads)
    {
        return; // Keep the previous ThreadPool
    }

    delete thread_pool_;
    thread_pool_ = new ThreadPool(nthreads);
}

} // namespace curaengine

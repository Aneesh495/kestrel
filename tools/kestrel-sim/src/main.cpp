#include "SITLSimulator.h"
#include <iostream>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <string>
#include <cstdint>

using namespace Kestrel::Sim;

namespace {

void print_usage() {
    std::cout
        << "Usage: kestrel-sim [duration_seconds]\n"
        << "       kestrel-sim --steps COUNT\n"
        << "       kestrel-sim --help\n"
        << "\n"
        << "Run the 500 Hz SITL flight simulator.\n"
        << "A positional duration is simulated seconds and must be finite and greater than zero.\n"
        << "--steps sets the number of 500 Hz ticks and must be a positive integer.\n";
}

bool parse_positive_double(const std::string& text, double& value) {
    char* end = nullptr;
    value = std::strtod(text.c_str(), &end);
    return end != text.c_str() && *end == '\0' && std::isfinite(value) && value > 0.0;
}

bool parse_positive_ull(const std::string& text, unsigned long long& value) {
    if (text.empty() || text[0] == '-') return false;
    char* end = nullptr;
    value = std::strtoull(text.c_str(), &end, 10);
    return end != text.c_str() && *end == '\0' && value > 0;
}

}  // namespace

int main(int argc, char** argv) {
    double missionDuration = 45.0; // seconds
    bool ticks_specified = false;
    unsigned long long requested_ticks = 0;

    if (argc > 1) {
        const std::string first = argv[1];
        if (first == "--help" || first == "-h") {
            if (argc != 2) {
                std::cerr << "kestrel-sim: --help does not accept extra arguments\n";
                return 2;
            }
            print_usage();
            return 0;
        }
        if (first == "--steps") {
            if (argc != 3 || !parse_positive_ull(argv[2], requested_ticks)) {
                std::cerr << "kestrel-sim: --steps requires a positive integer\n";
                print_usage();
                return 2;
            }
            ticks_specified = true;
        } else if (first.rfind("--", 0) == 0 || first == "-h") {
            std::cerr << "kestrel-sim: unknown option " << first << "\n";
            print_usage();
            return 2;
        } else {
            if (argc != 2 || !parse_positive_double(first, missionDuration)) {
                std::cerr << "kestrel-sim: duration must be a finite number greater than zero\n";
                print_usage();
                return 2;
            }
        }
    }

    std::cout << "===================================================================\n";
    std::cout << " KESTREL SOFTWARE-IN-THE-LOOP (SITL) AUTONOMOUS FLIGHT SIMULATOR\n";
    std::cout << " 500 Hz 6-DOF Dynamics | BEMT Rotor Aerodynamics | Dryden Turbulence\n";
    std::cout << "===================================================================\n";

    // Step simulation at 500 Hz (dt = 0.002s)
    double dt = 0.002;
    size_t totalTicks = 0;
    if (ticks_specified) {
        totalTicks = static_cast<size_t>(requested_ticks);
        missionDuration = static_cast<double>(requested_ticks) * dt;
    } else {
        const double ticks = missionDuration / dt;
        if (!std::isfinite(ticks) || ticks > static_cast<double>(SIZE_MAX)) {
            std::cerr << "kestrel-sim: duration is too large\n";
            return 2;
        }
        totalTicks = static_cast<size_t>(ticks);
    }

    std::cout << "Initializing Autonomous Inspection Mission (" << missionDuration << " simulated seconds)...\n";

    SITLSimulator sim;
    sim.Initialize();

    auto startTime = std::chrono::high_resolution_clock::now();

    std::cout << "Executing " << totalTicks << " physics and control loop ticks at 500 Hz...\n";

    for (size_t tick = 0; tick < totalTicks; ++tick) {
        sim.Step(dt);

        // Print HUD update every 5 seconds (2500 ticks)
        if (tick % 2500 == 0 || tick == totalTicks - 1) {
            sim.PrintTelemetryHUD();
        }

        if (sim.GetPhase() == EFlightPhase::Landed && tick > 15000) {
            std::cout << "\nAutonomous Mission Complete: Vehicle touched down and landed safely.\n";
            sim.PrintTelemetryHUD();
            break;
        }
    }

    auto endTime = std::chrono::high_resolution_clock::now();
    double wallTimeMs = std::chrono::duration<double, std::milli>(endTime - startTime).count();

    std::cout << "\n-------------------------------------------------------------------\n";
    std::cout << " SIMULATION BENCHMARK SUMMARY\n";
    std::cout << " Total Telemetry Samples Recorded: " << sim.GetHistory().size() << "\n";
    std::cout << " Wall Clock Execution Time:        " << wallTimeMs << " ms\n";
    std::cout << " Real-Time Factor (RTF):           " << (sim.GetState().position.z != 0.0 ? (sim.GetHistory().size() * dt * 1000.0) / wallTimeMs : 0.0) << "x speed of light\n";
    std::cout << " Exporting Telemetry Logs (telemetry.csv, telemetry.json)... ";

    sim.ExportTelemetryCSV("telemetry.csv");
    sim.ExportTelemetryJSON("telemetry.json");
    std::cout << "DONE.\n";
    std::cout << "-------------------------------------------------------------------\n";

    return 0;
}

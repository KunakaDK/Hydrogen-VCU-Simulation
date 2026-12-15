// Runs every scenario, prints a summary and writes CSV traces to results/.
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

#include "scenarios.hpp"

using namespace vcu;

int main(int argc, char** argv) {
    const std::string out = argc > 1 ? argv[1] : "results";
    std::filesystem::create_directories(out);
    std::vector<Scenario> all = {nominal(EmsStrategy::POWER_FOLLOWER), nominal(EmsStrategy::THERMOSTAT), bms_timeout(),
                                 bms_counter_frozen(), precharge_failure(), brake_override(), battery_overtemp(),
                                 fc_fault(), h2_low(), pedal_out_of_range(), high_soc_regen()};
    std::ofstream sum(out + "/summary.csv");
    sum << "scenario,final_state,end_time_s,distance_km,h2_kg,h2_kg_per_100km,h2_soc_corrected_kg_per_100km,fc_avg_eff,soc_start,soc_min,soc_max,soc_end,"
           "fc_starts,fc_energy_kwh,regen_kwh,batt_throughput_kwh,speed_rms_err_kmh,max_fc_ramp_kw_s,max_batt_temp_c,first_safe_state_s,"
           "frames_sent,frames_rejected,dtcs\n";
    for (auto& sc : all) {
        const auto r = run(sc);
        write_trace_csv(r, out + "/trace_" + sc.name + ".csv");
        std::string codes;
        for (const auto& d : r.dtcs) codes += (codes.empty() ? "" : " ") + d.code;
        sum << sc.name << ',' << to_string(r.final_state) << ',' << r.end_time << ',' << r.distance_km << ',' << r.h2_kg
            << ',' << r.h2_kg_per_100km << ',' << r.h2_corrected_per_100km << ',' << r.fc_avg_eff << ',' << r.soc_start << ',' << r.soc_min << ',' << r.soc_max << ',' << r.soc_end
            << ',' << r.fc_starts << ',' << r.fc_energy_kwh << ',' << r.regen_kwh << ',' << r.batt_throughput_kwh << ',' << r.speed_rms_err_kmh << ','
            << r.max_fc_ramp_kw_s << ',' << r.max_temp_c << ',' << r.first_safe_state_t << ',' << r.frames_sent << ','
            << r.frames_rejected << ',' << codes << '\n';

        std::cout << "=== " << sc.name << " (final " << to_string(r.final_state) << ", t=" << std::fixed
                  << std::setprecision(2) << r.end_time << " s)\n";
        for (const auto& [t, s] : r.transitions) std::cout << "  " << std::setw(8) << t << " s  " << s << '\n';
        for (const auto& d : r.dtcs) std::cout << "  " << std::setw(8) << d.t << " s  DTC " << d.code << "  " << d.text << '\n';
        std::cout << std::setprecision(3) << "  distance " << r.distance_km << " km, H2 " << r.h2_kg << " kg ("
                  << r.h2_kg_per_100km << " kg/100 km; SOC-corrected " << r.h2_corrected_per_100km << ", FC eff " << r.fc_avg_eff << "), SOC " << r.soc_start << " -> " << r.soc_end << " [min "
                  << r.soc_min << ", max " << r.soc_max << "], FC starts " << r.fc_starts << ", regen " << r.regen_kwh
                  << " kWh, speed RMS error " << r.speed_rms_err_kmh << " km/h\n";
    }
    return 0;
}

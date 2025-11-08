#include "interrupts_101220575_101248498.hpp"

// Simulates a trace execution recursively
std::tuple<std::string, std::string, int> simulate_trace(
    std::vector<std::string> trace_file,
    int time,
    std::vector<std::string> vectors,
    std::vector<int> delays,
    std::vector<external_file> external_files,
    PCB current,
    std::vector<PCB> wait_queue
) {
    std::string execution = "";
    std::string system_status = "";
    int current_time = time;

    for (size_t i = 0; i < trace_file.size(); i++) {
        auto [activity, duration_intr, program_name] = parse_trace(trace_file[i]);

        // ---------- CPU ----------
        if (activity == "CPU") {
            execution += std::to_string(current_time) + ", " + std::to_string(duration_intr) + ", CPU Burst\n";
            current_time += duration_intr;
        }

        // ---------- SYSCALL ----------
        else if (activity == "SYSCALL") {
            auto [intr, t] = intr_boilerplate(current_time, duration_intr, 10, vectors);
            execution += intr;
            current_time = t;

            execution += std::to_string(current_time) + ", " + std::to_string(delays[duration_intr]) + ", SYSCALL ISR\n";
            current_time += delays[duration_intr];

            execution += std::to_string(current_time) + ", 1, IRET\n";
            current_time++;
        }

        // ---------- END_IO ----------
        else if (activity == "END_IO") {
            auto [intr, t] = intr_boilerplate(current_time, duration_intr, 10, vectors);
            execution += intr;
            current_time = t;

            execution += std::to_string(current_time) + ", " + std::to_string(delays[duration_intr]) + ", ENDIO ISR\n";
            current_time += delays[duration_intr];

            execution += std::to_string(current_time) + ", 1, IRET\n";
            current_time++;
        }

        // ---------- FORK ----------
        else if (activity == "FORK") {
            auto [intr, t] = intr_boilerplate(current_time, 2, 10, vectors);
            execution += intr;
            current_time = t;

            // Clone the PCB (child inherits parent's info)
            PCB child(current.PID + 1, current.PID, current.program_name, current.size, -1);

            execution += std::to_string(current_time) + ", " + std::to_string(duration_intr) + ", cloning PCB\n";
            current_time += duration_intr;

            // Try allocating memory to child
            if (!allocate_memory(&child)) {
                std::cerr << "ERROR: Memory allocation failed for child process.\n";
            }

            // Update states
            child.program_name = current.program_name;
            current.partition_number = current.partition_number;
            child.size = current.size;
            current.PPID = current.PID;
            current.PID = current.PID;
            child.PPID = current.PID;

            wait_queue.push_back(current);  // parent waits
            system_status += "time: " + std::to_string(current_time) +
                             "; current trace: FORK, " + std::to_string(duration_intr) + "\n" +
                             print_PCB(child, wait_queue) + "\n";

            execution += std::to_string(current_time) + ", 0, scheduler called\n";
            execution += std::to_string(++current_time) + ", 1, IRET\n";

            // --- Collect child trace ---
            std::vector<std::string> child_trace;
            bool skip = true, exec_flag = false;
            int parent_index = 0;

            for (size_t j = i; j < trace_file.size(); j++) {
                auto [_a, _d, _p] = parse_trace(trace_file[j]);
                if (skip && _a == "IF_CHILD") {
                    skip = false;
                    continue;
                } else if (_a == "IF_PARENT") {
                    skip = true;
                    parent_index = j;
                    if (exec_flag) break;
                } else if (skip && _a == "ENDIF") {
                    skip = false;
                    continue;
                } else if (!skip && _a == "EXEC") {
                    skip = true;
                    child_trace.push_back(trace_file[j]);
                    exec_flag = true;
                }

                if (!skip) child_trace.push_back(trace_file[j]);
            }

            i = parent_index;

            // --- Run the child process (recursively) ---
            auto [child_exec, child_sys, end_time] =
                simulate_trace(child_trace, current_time, vectors, delays, external_files, child, wait_queue);

            execution += child_exec;
            system_status += child_sys;
            current_time = end_time;

            // Child done → remove it from wait queue before parent resumes
            if (!wait_queue.empty()) {
            wait_queue.pop_back();
            }
        }

        // ---------- EXEC ----------
        else if (activity == "EXEC") {
            auto [intr, t] = intr_boilerplate(current_time, 3, 10, vectors);
            execution += intr;
            current_time = t;

            execution += std::to_string(current_time) + ", " + std::to_string(duration_intr) + ", EXEC ISR\n";
            current_time += duration_intr;

            // Find the program in external_files
            unsigned int size = get_size(program_name, external_files);
            if (size == (unsigned int)-1) {
                std::cerr << "ERROR: Program " << program_name << " not found in external_files!\n";
                continue;
            }

            // Load program to memory
            free_memory(&current);
            current.program_name = program_name;
            current.size = size;

            if (!allocate_memory(&current)) {
                std::cerr << "ERROR: Not enough space for program " << program_name << "!\n";
            }

            int load_time = size * 15;
            execution += std::to_string(current_time) + ", " + std::to_string(load_time) + ", loading program into memory\n";
            current_time += load_time;

            execution += std::to_string(current_time) + ", 3, marking partition as occupied\n";
            current_time += 3;

            execution += std::to_string(current_time) + ", 6, updating PCB\n";
            current_time += 6;

            system_status += "time: " + std::to_string(current_time) +
                             "; current trace: EXEC " + program_name + ", " +
                             std::to_string(duration_intr) + "\n" +
                             print_PCB(current, wait_queue) + "\n";

            execution += std::to_string(current_time) + ", 0, scheduler called\n";
            execution += std::to_string(++current_time) + ", 1, IRET\n";

            // --- Read external trace ---
            std::ifstream exec_trace_file(program_name + ".txt");
            std::vector<std::string> exec_traces;
            std::string exec_trace;
            while (std::getline(exec_trace_file, exec_trace)) {
                exec_traces.push_back(exec_trace);
            }

            // --- Run the external program (recursively) ---
            auto [exec_output, exec_sys, end_time] =
                simulate_trace(exec_traces, current_time, vectors, delays, external_files, current, wait_queue);

            execution += exec_output;
            system_status += exec_sys;
            current_time = end_time;

            break; // prevents parent from re-running code post-EXEC
        }
    }

    return {execution, system_status, current_time};
}

// -----------------------------------------------------
// Main Entry Point
// -----------------------------------------------------
int main(int argc, char** argv) {
    auto [vectors, delays, external_files] = parse_args(argc, argv);
    std::ifstream input_file(argv[1]);
    print_external_files(external_files);

    PCB current(0, -1, "init", 1, -1);
    if (!allocate_memory(&current)) {
        std::cerr << "ERROR! Memory allocation failed!\n";
    }

    std::vector<PCB> wait_queue;
    std::vector<std::string> trace_file;
    std::string trace;

    while (std::getline(input_file, trace)) {
        trace_file.push_back(trace);
    }
    input_file.close();

    auto [execution, system_status, _] = simulate_trace(
        trace_file, 0, vectors, delays, external_files, current, wait_queue
    );

    write_output(execution, "execution.txt");
    write_output(system_status, "system_status.txt");

    return 0;
}

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <algorithm>
#include "sim_proc.h"

// ========== Helper Functions ==========

int get_execution_latency(int op_type) {
    if (op_type == 0) return 1;
    if (op_type == 1) return 2;
    if (op_type == 2) return 5;
    return 1;
}

void wakeup_instruction(instruction* instr, int rob_tag) {
    if (instr->src1_tag == rob_tag) {
        instr->src1_ready = true;
    }
    if (instr->src2_tag == rob_tag) {
        instr->src2_ready = true;
    }
}

// ========== Pipeline Stage Functions ==========

void Fetch(ProcessorState& state) {
    // Do nothing if trace is depleted or DE is not empty
    if (state.trace_depleted || !state.DE.empty()) {
        return;
    }
    
    // Fetch up to WIDTH instructions
    for (unsigned int i = 0; i < state.params.width; i++) {
        instruction* instr = new instruction();
        uint64_t pc;
        int op_type, dest, src1, src2;
        
        if (fscanf(state.trace_fp, "%lx %d %d %d %d", &pc, &op_type, &dest, &src1, &src2) != EOF) {
            instr->pc = pc;
            instr->op_type = op_type;
            instr->dest_reg = dest;
            instr->src1_reg = src1;
            instr->src2_reg = src2;
            instr->seq_no = state.instruction_count++;
            instr->fe_begin = state.current_cycle;
            instr->de_begin = state.current_cycle + 1;  // Will enter DE next cycle
            
            state.DE.push_back(instr);
            state.all_instructions.push_back(instr);
        } else {
            // No more instructions in trace
            state.trace_depleted = true;
            delete instr;
            break;
        }
    }
}

void Decode(ProcessorState& state) {
    // If DE is empty or RN is not empty, do nothing
    if (state.DE.empty() || !state.RN.empty()) {
        return;
    }
    
    // Move decode bundle from DE to RN
    for (auto instr : state.DE) {
        instr->rn_begin = state.current_cycle + 1;  // Will enter RN next cycle
        state.RN.push_back(instr);
    }
    state.DE.clear();
}

void Rename(ProcessorState& state) {
    // If RN is empty, do nothing
    if (state.RN.empty()) {
        return;
    }
    
    // Check if RR is empty and ROB has enough free entries
    if (!state.RR.empty() || state.get_rob_free_count() < (int)state.RN.size()) {
        return;
    }
    
    // Process rename bundle in program order
    for (auto instr : state.RN) {
        // rn_begin was already set when instruction entered RN (in Decode)
        
        // Allocate ROB entry
        int rob_entry = state.allocate_rob_entry();
        instr->rob_entry = rob_entry;
        
        state.ROB[rob_entry].valid = true;
        state.ROB[rob_entry].ready = false;
        state.ROB[rob_entry].dest_reg = instr->dest_reg;
        state.ROB[rob_entry].instr = instr;
        
        // Rename source registers
        if (instr->src1_reg != -1) {
            // Register 0 is always ready (hardwired to 0 in MIPS)
            if (instr->src1_reg == 0) {
                instr->src1_ready = true;
                instr->src1_tag = -1;
            } else {
                int src1_tag = state.RMT[instr->src1_reg];
                if (src1_tag == -1) {
                    // Source is ready in ARF
                    instr->src1_ready = true;
                    instr->src1_tag = -1;
                } else {
                    // Source is in ROB
                    instr->src1_tag = src1_tag;
                    instr->src1_ready = state.ROB[src1_tag].ready;
                }
            }
        } else {
            instr->src1_ready = true;
            instr->src1_tag = -1;
        }
        
        if (instr->src2_reg != -1) {
            // Register 0 is always ready (hardwired to 0 in MIPS)
            if (instr->src2_reg == 0) {
                instr->src2_ready = true;
                instr->src2_tag = -1;
            } else {
                int src2_tag = state.RMT[instr->src2_reg];
                if (src2_tag == -1) {
                    // Source is ready in ARF
                    instr->src2_ready = true;
                    instr->src2_tag = -1;
                } else {
                    // Source is in ROB
                    instr->src2_tag = src2_tag;
                    instr->src2_ready = state.ROB[src2_tag].ready;
                }
            }
        } else {
            instr->src2_ready = true;
            instr->src2_tag = -1;
        }
        
        // Rename destination register
        if (instr->dest_reg != -1) {
            state.RMT[instr->dest_reg] = rob_entry;
        }
        
        instr->rr_begin = state.current_cycle + 1;  // Will enter RR next cycle
        state.RR.push_back(instr);
    }
    state.RN.clear();
}

void RegRead(ProcessorState& state) {
    // If RR is empty, do nothing
    if (state.RR.empty()) {
        return;
    }
    
    // If DI is not empty, do nothing
    if (!state.DI.empty()) {
        return;
    }
    
    // Process register read bundle
    for (auto instr : state.RR) {
        // Check ROB readiness again (in case it became ready in Writeback)
        if (!instr->src1_ready && instr->src1_tag >= 0) {
            if (state.ROB[instr->src1_tag].ready) instr->src1_ready = true;
            // Check for ROB reuse (producer retired)
            if (state.ROB[instr->src1_tag].valid && state.ROB[instr->src1_tag].instr->seq_no > instr->seq_no) instr->src1_ready = true;
            if (!state.ROB[instr->src1_tag].valid) instr->src1_ready = true;
        }
        if (!instr->src2_ready && instr->src2_tag >= 0) {
            if (state.ROB[instr->src2_tag].ready) instr->src2_ready = true;
            // Check for ROB reuse (producer retired)
            if (state.ROB[instr->src2_tag].valid && state.ROB[instr->src2_tag].instr->seq_no > instr->seq_no) instr->src2_ready = true;
            if (!state.ROB[instr->src2_tag].valid) instr->src2_ready = true;
        }

        instr->di_begin = state.current_cycle + 1;  // Will enter DI next cycle
        state.DI.push_back(instr);
    }
    state.RR.clear();
}

void Dispatch(ProcessorState& state) {
    // If DI is empty, do nothing
    if (state.DI.empty()) {
        return;
    }
    
    // Check if IQ has enough free entries
    int free_iq = state.params.iq_size - state.IQ.size();
    if (free_iq < (int)state.DI.size()) {
        return;
    }
    
    // Dispatch all instructions from DI to IQ
    for (auto instr : state.DI) {
        // Check ROB readiness again
        if (!instr->src1_ready && instr->src1_tag >= 0) {
            if (state.ROB[instr->src1_tag].ready) instr->src1_ready = true;
            // Check for ROB reuse (producer retired)
            if (state.ROB[instr->src1_tag].valid && state.ROB[instr->src1_tag].instr->seq_no > instr->seq_no) instr->src1_ready = true;
            if (!state.ROB[instr->src1_tag].valid) instr->src1_ready = true;
        }
        if (!instr->src2_ready && instr->src2_tag >= 0) {
            if (state.ROB[instr->src2_tag].ready) instr->src2_ready = true;
            // Check for ROB reuse (producer retired)
            if (state.ROB[instr->src2_tag].valid && state.ROB[instr->src2_tag].instr->seq_no > instr->seq_no) instr->src2_ready = true;
            if (!state.ROB[instr->src2_tag].valid) instr->src2_ready = true;
        }

        // Instruction will be available for issue starting next cycle
        instr->is_begin = state.current_cycle + 1;
        state.IQ.push_back(instr);
    }
    state.DI.clear();
}

void Issue(ProcessorState& state) {
    // Issue up to WIDTH ready instructions from IQ to execute_list
    // Can issue out-of-order based on operand readiness
    int issued = 0;
    
    // Check execute_list capacity (max WIDTH*5 per spec)
    int max_execute = state.params.width * 5;
    
    while (issued < (int)state.params.width && !state.IQ.empty()) {
        // Check if execute_list has space
        if ((int)state.execute_list.size() >= max_execute) {
            break;  // Execute stage is full
        }
        
        // Find oldest READY instruction in IQ that can issue this cycle
        instruction* oldest_ready = nullptr;
        int oldest_ready_idx = -1;
        
        for (size_t i = 0; i < state.IQ.size(); i++) {
            instruction* instr = state.IQ[i];
            
            // Can only issue if we've reached the cycle when instruction is available
            if (state.current_cycle < instr->is_begin) {
                continue;
            }
            
            // Update operand ready status from ROB
            if (instr->src1_tag >= 0 && instr->src1_tag < (int)state.params.rob_size) {
                if (state.ROB[instr->src1_tag].ready) {
                    instr->src1_ready = true;
                }
                // Check for ROB reuse (producer retired)
                if (state.ROB[instr->src1_tag].valid && state.ROB[instr->src1_tag].instr->seq_no > instr->seq_no) instr->src1_ready = true;
                if (!state.ROB[instr->src1_tag].valid) instr->src1_ready = true;
            }
            if (instr->src2_tag >= 0 && instr->src2_tag < (int)state.params.rob_size) {
                if (state.ROB[instr->src2_tag].ready) {
                    instr->src2_ready = true;
                }
                // Check for ROB reuse (producer retired)
                if (state.ROB[instr->src2_tag].valid && state.ROB[instr->src2_tag].instr->seq_no > instr->seq_no) instr->src2_ready = true;
                if (!state.ROB[instr->src2_tag].valid) instr->src2_ready = true;
            }
            
            // Check if operands are ready
            if (!instr->src1_ready || !instr->src2_ready) {
                continue;  // Not ready, skip this instruction
            }
            
            // Find the oldest ready instruction
            if (oldest_ready == nullptr || instr->seq_no < oldest_ready->seq_no) {
                oldest_ready = instr;
                oldest_ready_idx = i;
            }
        }
        
        if (oldest_ready == nullptr) {
            break;  // No ready instructions to issue
        }
        
        // Issue to execute_list
        // ex_begin will be set in Execute when execution actually starts
        oldest_ready->ex_cycles_left = get_execution_latency(oldest_ready->op_type);
        
        state.execute_list.push_back(oldest_ready);
        state.IQ.erase(state.IQ.begin() + oldest_ready_idx);
        issued++;
    }
}

void Execute(ProcessorState& state) {
    std::vector<instruction*> completed;
    
    // Process all instructions in execute_list
    for (auto it = state.execute_list.begin(); it != state.execute_list.end(); ) {
        instruction* instr = *it;
        
        // Operands must be ready to execute (should already be ready when entering execute_list)
        if (instr->src1_ready && instr->src2_ready) {
            // Set ex_begin on first cycle of actual execution
            if (instr->ex_begin == 0) {
                instr->ex_begin = state.current_cycle;
            }
            
            // Decrement execution cycles
            instr->ex_cycles_left--;
            
            if (instr->ex_cycles_left == 0) {
                // Instruction completed execution
                instr->wb_begin = state.current_cycle + 1;
                
                // Don't mark ready here - that happens in Writeback stage
                completed.push_back(instr);
                it = state.execute_list.erase(it);
            } else {
                ++it;
            }
        } else {
            // Operands not ready, just wait
            ++it;
        }
    }
    
    // Move completed instructions to WB and wakeup dependents
    for (auto instr : completed) {
        state.WB.push_back(instr);
        
        int rob_tag = instr->rob_entry;
        
        // Wakeup instructions in IQ
        for (auto iq_instr : state.IQ) {
            wakeup_instruction(iq_instr, rob_tag);
        }
        
        // Wakeup instructions in DI
        for (auto di_instr : state.DI) {
            wakeup_instruction(di_instr, rob_tag);
        }
        
        // Wakeup instructions in RR
        for (auto rr_instr : state.RR) {
            wakeup_instruction(rr_instr, rob_tag);
        }
        
        // Wakeup instructions in execute_list
        for (auto ex_instr : state.execute_list) {
            wakeup_instruction(ex_instr, rob_tag);
        }
    }
}

void Writeback(ProcessorState& state) {
    // Process the writeback bundle in WB
    for (auto instr : state.WB) {
        // Mark instruction as ready in ROB
        state.ROB[instr->rob_entry].ready = true;
    }
    state.WB.clear();
}

void Retire(ProcessorState& state) {
    // Retire up to WIDTH consecutive ready instructions from head of ROB
    int retired = 0;
    
    while (retired < (int)state.params.width && state.rob_count > 0) {
        rob_entry& entry = state.ROB[state.rob_head];
        
        if (!entry.valid || !entry.ready) {
            break; // Head not ready
        }
        
        // Retire the instruction
        instruction* instr = entry.instr;
        // Track actual retire cycle for RT duration calculation
        instr->rt_end = state.current_cycle;
        
        // Update RMT if this was the latest mapping
        if (instr->dest_reg != -1) {
            if (state.RMT[instr->dest_reg] == state.rob_head) {
                state.RMT[instr->dest_reg] = -1;
            }
        }
        
        // Free ROB entry
        entry.valid = false;
        entry.ready = false;
        entry.dest_reg = -1;
        entry.instr = nullptr;
        
        state.rob_head = (state.rob_head + 1) % state.params.rob_size;
        state.rob_count--;
        retired++;
    }
}

bool Advance_Cycle(ProcessorState& state) {
    // Check if pipeline is empty and trace is depleted
    if (state.trace_depleted && 
        state.DE.empty() && 
        state.RN.empty() && 
        state.RR.empty() && 
        state.DI.empty() && 
        state.IQ.empty() && 
        state.execute_list.empty() && 
        state.WB.empty() && 
        state.rob_count == 0) {
        
        static bool pipeline_empty = false;
        if (!pipeline_empty) {
            pipeline_empty = true;
            state.current_cycle++;
            return true; // Run one more cycle to match validation counting
        }
        return false;  // Simulation done
    }
    
    state.current_cycle++;
    return true;
}

// ========== Output Functions ==========

void print_instruction(instruction* instr) {
    printf("%llu fu{%d} src{%d,%d} dst{%d} ",
           (unsigned long long)instr->seq_no, instr->op_type, 
           instr->src1_reg, instr->src2_reg, instr->dest_reg);
    
    // Calculate durations based on begin times of next stage
    uint64_t fe_duration = instr->de_begin - instr->fe_begin;
    uint64_t de_duration = instr->rn_begin - instr->de_begin;
    uint64_t rn_duration = instr->rr_begin - instr->rn_begin;
    uint64_t rr_duration = instr->di_begin - instr->rr_begin;
    uint64_t di_duration = instr->is_begin - instr->di_begin;
    uint64_t is_duration = instr->ex_begin - instr->is_begin;
    
    printf("FE{%llu,%llu} ", (unsigned long long)instr->fe_begin, (unsigned long long)fe_duration);
    printf("DE{%llu,%llu} ", (unsigned long long)instr->de_begin, (unsigned long long)de_duration);
    printf("RN{%llu,%llu} ", (unsigned long long)instr->rn_begin, (unsigned long long)rn_duration);
    printf("RR{%llu,%llu} ", (unsigned long long)instr->rr_begin, (unsigned long long)rr_duration);
    printf("DI{%llu,%llu} ", (unsigned long long)instr->di_begin, (unsigned long long)di_duration);
    printf("IS{%llu,%llu} ", (unsigned long long)instr->is_begin, (unsigned long long)is_duration);
    
    int ex_latency = get_execution_latency(instr->op_type);
    printf("EX{%llu,%d} ", (unsigned long long)instr->ex_begin, ex_latency);
    
    printf("WB{%llu,%d} ", (unsigned long long)instr->wb_begin, 1);
    
    // RT format: begin = wb_begin + 1, duration = rt_end - wb_begin
    uint64_t rt_begin_fmt = instr->wb_begin + 1;
    uint64_t rt_duration_fmt = instr->rt_end - instr->wb_begin;
    printf("RT{%llu,%llu}\n", (unsigned long long)rt_begin_fmt, (unsigned long long)rt_duration_fmt);
}

void print_final_stats(ProcessorState& state, int argc, char* argv[]) {
    printf("# === Simulator Command =========\n");
    printf("# ./sim");
    for (int i = 1; i < argc; i++) {
        printf(" %s", argv[i]);
    }
    printf("\n");
    
    printf("# === Processor Configuration ===\n");
    printf("# ROB_SIZE = %lu\n", state.params.rob_size);
    printf("# IQ_SIZE  = %lu\n", state.params.iq_size);
    printf("# WIDTH    = %lu\n", state.params.width);
    
    printf("# === Simulation Results ========\n");
    printf("# Dynamic Instruction Count    = %llu\n", (unsigned long long)state.all_instructions.size());
    printf("# Cycles                       = %llu\n", (unsigned long long)state.current_cycle);
    
    double ipc = (double)state.all_instructions.size() / (double)state.current_cycle;
    printf("# Instructions Per Cycle (IPC) = %.2f\n", ipc);
}

// ========== Main Function ==========

int main (int argc, char* argv[])
{
    FILE *FP;
    char *trace_file;
    proc_params params;
    
    if (argc != 5)
    {
        printf("Error: Wrong number of inputs:%d\n", argc-1);
        exit(EXIT_FAILURE);
    }
    
    params.rob_size     = strtoul(argv[1], NULL, 10);
    params.iq_size      = strtoul(argv[2], NULL, 10);
    params.width        = strtoul(argv[3], NULL, 10);
    trace_file          = argv[4];
    
    // Open trace_file in read mode
    FP = fopen(trace_file, "r");
    if(FP == NULL)
    {
        printf("Error: Unable to open file %s\n", trace_file);
        exit(EXIT_FAILURE);
    }
    
    // Initialize processor state
    ProcessorState state;
    state.init(params, FP);
    
    // Main simulation loop
    // Start at cycle 0, process stages, then advance
    int safety_counter = 0;
    const int MAX_CYCLES = 50000; // Safety limit for debugging
    
    do {
        Retire(state);
        Writeback(state);
        Execute(state);
        Issue(state);
        Dispatch(state);
        RegRead(state);
        Rename(state);
        Decode(state);
        Fetch(state);
        
        safety_counter++;
        if (safety_counter > MAX_CYCLES) {
            fprintf(stderr, "ERROR: Exceeded %d cycles - possible infinite loop!\n", MAX_CYCLES);
            fprintf(stderr, "Current state: cycle=%llu, instructions=%lu, trace_depleted=%d\n", 
                    state.current_cycle, state.all_instructions.size(), state.trace_depleted);
            fprintf(stderr, "Pipeline: DE=%lu RN=%lu RR=%lu DI=%lu IQ=%lu exec=%lu WB=%lu ROB=%d\n",
                    state.DE.size(), state.RN.size(), state.RR.size(), state.DI.size(),
                    state.IQ.size(), state.execute_list.size(), state.WB.size(), state.rob_count);
            
            // Debug: show what's in execute_list
            if (state.execute_list.size() > 0) {
                fprintf(stderr, "Instructions in execute_list:\n");
                for (size_t i = 0; i < state.execute_list.size() && i < 10; i++) {
                    instruction* instr = state.execute_list[i];
                    fprintf(stderr, "  [%lu] seq=%llu src1_tag=%d src1_ready=%d src2_tag=%d src2_ready=%d ex_cycles_left=%llu\n",
                            i, instr->seq_no, instr->src1_tag, instr->src1_ready, 
                            instr->src2_tag, instr->src2_ready, instr->ex_cycles_left);
                    // Check if tags match ROB state
                    if (instr->src1_tag >= 0 && instr->src1_tag < (int)state.params.rob_size) {
                        bool rob_ready = state.ROB[instr->src1_tag].ready;
                        if (rob_ready && !instr->src1_ready) {
                            fprintf(stderr, "    WARNING: src1_tag=%d is ready in ROB but instr shows not ready!\n", 
                                    instr->src1_tag);
                        }
                    }
                    if (instr->src2_tag >= 0 && instr->src2_tag < (int)state.params.rob_size) {
                        bool rob_ready = state.ROB[instr->src2_tag].ready;
                        if (rob_ready && !instr->src2_ready) {
                            fprintf(stderr, "    WARNING: src2_tag=%d is ready in ROB but instr shows not ready!\n", 
                                    instr->src2_tag);
                        }
                    }
                }
            }
            
            // Debug: show ROB state
            fprintf(stderr, "ROB state (head=%d, tail=%d, count=%d):\n", 
                    state.rob_head, state.rob_tail, state.rob_count);
            for (int i = 0; i < (int)state.params.rob_size; i++) {
                if (state.ROB[i].valid) {
                    fprintf(stderr, "  ROB[%d]: valid=%d ready=%d dest=%d seq=%llu\n",
                            i, state.ROB[i].valid, state.ROB[i].ready, 
                            state.ROB[i].dest_reg, state.ROB[i].instr->seq_no);
                }
            }
            
            // Debug: show IQ contents
            fprintf(stderr, "\nIQ contents (%zu entries):\n", state.IQ.size());
            for (size_t i = 0; i < state.IQ.size(); i++) {
                instruction* instr = state.IQ[i];
                fprintf(stderr, "  IQ[%zu]: seq=%llu src1_tag=%d src1_ready=%d src2_tag=%d src2_ready=%d\n",
                        i, instr->seq_no, instr->src1_tag, instr->src1_ready, 
                        instr->src2_tag, instr->src2_ready);
            }
            
            break;
        }
    } while (Advance_Cycle(state));
    
    // Print per-instruction timing
    for (auto instr : state.all_instructions) {
        print_instruction(instr);
    }
    
    // Print final statistics
    print_final_stats(state, argc, argv);
    
    fclose(FP);
    return 0;
}

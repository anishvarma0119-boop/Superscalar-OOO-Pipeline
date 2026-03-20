#ifndef SIM_PROC_H
#define SIM_PROC_H

#include <vector>
#include <inttypes.h>

#define NUM_ARCH_REGS 67

typedef struct proc_params{
    unsigned long int rob_size;
    unsigned long int iq_size;
    unsigned long int width;
}proc_params;

// Instruction structure
typedef struct instruction {
    uint64_t pc;
    int op_type;        // 0, 1, or 2
    int dest_reg;       // -1 if no destination
    int src1_reg;       // -1 if no src1
    int src2_reg;       // -1 if no src2
    
    // Timing information
    uint64_t seq_no;    // Sequence number for age tracking
    uint64_t fe_begin;  // Fetch begin cycle
    uint64_t de_begin;  // Decode begin cycle
    uint64_t rn_begin;  // Rename begin cycle
    uint64_t rr_begin;  // Register Read begin cycle
    uint64_t di_begin;  // Dispatch begin cycle
    uint64_t is_begin;  // Issue begin cycle
    uint64_t ex_begin;  // Execute begin cycle
    uint64_t wb_begin;  // Writeback begin cycle
    uint64_t rt_begin;  // Retire begin cycle
    uint64_t rt_end;    // Retire end cycle (for multi-cycle retire)
    
    // Renamed operands
    int src1_tag;       // ROB tag for src1 (-1 if ready from ARF)
    int src2_tag;       // ROB tag for src2 (-1 if ready from ARF)
    bool src1_ready;
    bool src2_ready;
    
    int rob_entry;      // ROB entry number
    
    // Execute timing
    uint64_t ex_cycles_left;  // Cycles remaining in execution
    
    instruction() {
        pc = 0;
        op_type = 0;
        dest_reg = -1;
        src1_reg = -1;
        src2_reg = -1;
        seq_no = 0;
        fe_begin = de_begin = rn_begin = rr_begin = di_begin = 0;
        is_begin = ex_begin = wb_begin = rt_begin = rt_end = 0;
        src1_tag = -1;
        src2_tag = -1;
        src1_ready = false;
        src2_ready = false;
        rob_entry = -1;
        ex_cycles_left = 0;
    }
} instruction;

// ROB entry
typedef struct rob_entry {
    bool valid;
    bool ready;         // Instruction has completed execution
    int dest_reg;       // Architectural register (-1 if none)
    instruction* instr; // Pointer to instruction
    
    rob_entry() {
        valid = false;
        ready = false;
        dest_reg = -1;
        instr = nullptr;
    }
} rob_entry;

// Processor state class
class ProcessorState {
public:
    proc_params params;
    FILE* trace_fp;
    
    // Pipeline registers
    std::vector<instruction*> DE;  // Decode bundle
    std::vector<instruction*> RN;  // Rename bundle
    std::vector<instruction*> RR;  // Register Read bundle
    std::vector<instruction*> DI;  // Dispatch bundle
    
    // Queues
    std::vector<instruction*> IQ;           // Issue Queue
    std::vector<instruction*> execute_list; // Execute pipeline
    std::vector<instruction*> WB;           // Writeback bundle
    
    // ROB (circular queue)
    std::vector<rob_entry> ROB;
    int rob_head;
    int rob_tail;
    int rob_count;
    
    // Rename Map Table (RMT) - maps arch reg to ROB tag
    int RMT[NUM_ARCH_REGS];
    
    // Architectural Register File (ARF) - for valid bits
    bool ARF[NUM_ARCH_REGS];
    
    // Simulation state
    uint64_t current_cycle;
    uint64_t instruction_count;
    bool trace_depleted;
    
    // Flags for stage advancement control
    bool rr_was_not_empty_at_cycle_start;
    bool reg_read_processed_this_cycle;
    size_t di_size_at_cycle_start;
    size_t rr_size_at_cycle_start;
    size_t rn_size_at_cycle_start;
    
    // Storage for all instructions
    std::vector<instruction*> all_instructions;
    
    // Instructions retired this cycle (for timing recording)
    std::vector<instruction*> retired_instructions;
    
    ProcessorState() {
        rob_head = 0;
        rob_tail = 0;
        rob_count = 0;
        current_cycle = 0;
        instruction_count = 0;
        trace_depleted = false;
        trace_fp = nullptr;
        rr_was_not_empty_at_cycle_start = false;
        reg_read_processed_this_cycle = false;
        di_size_at_cycle_start = 0;
        rr_size_at_cycle_start = 0;
        rn_size_at_cycle_start = 0;
        
        // Initialize RMT - all map to -1 (valid in ARF)
        for (int i = 0; i < NUM_ARCH_REGS; i++) {
            RMT[i] = -1;
            ARF[i] = true;
        }
    }
    
    ~ProcessorState() {
        // Clean up all instructions
        for (auto instr : all_instructions) {
            delete instr;
        }
    }
    
    void init(proc_params p, FILE* fp) {
        params = p;
        trace_fp = fp;
        
        // Resize ROB
        ROB.resize(params.rob_size);
    }
    
    int get_rob_free_count() {
        return params.rob_size - rob_count;
    }
    
    int allocate_rob_entry() {
        if (rob_count >= (int)params.rob_size) return -1;
        
        int entry = rob_tail;
        rob_tail = (rob_tail + 1) % params.rob_size;
        rob_count++;
        return entry;
    }
};

// Function declarations
void Fetch(ProcessorState& state);
void Decode(ProcessorState& state);
void Rename(ProcessorState& state);
void RegRead(ProcessorState& state);
void Dispatch(ProcessorState& state);
void Issue(ProcessorState& state);
void Execute(ProcessorState& state);
void Writeback(ProcessorState& state);
void Retire(ProcessorState& state);
bool Advance_Cycle(ProcessorState& state);
void print_instruction(instruction* instr);
void print_final_stats(ProcessorState& state, int argc, char* argv[]);

#endif

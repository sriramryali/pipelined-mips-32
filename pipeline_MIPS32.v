// Implementation of a 5-stage pipelined MIPS32 processor

// we are implementing a processor with MIPS32 ISA
// there are a total of 14 operations, instruction and registers are of 32 bits and are word addressable
// 5 types of instructions are implemented : reg-reg(RR), reg-imm(RI), load, store and branch
// this project uses a two-phase clock approach to avoid race conditions(instead of forwarding logic) -> not used for practical usage
// this is an academic pipeline model without hazard detection or data forwarding
// here, flush effects using TAKEN_BRANCH, not pipeline flushing, this might cause penalty of 2-3 instructions -> practically this might be a pipeline flush or branch prediction + squash
// HLT instruction stops future instructions, but some previous instructions in pipeline might complete partially
// for reg-reg instruction -> opcode : [31:26], rs : [25:21], rt : [20:16], rd : [15:11], unused : [10:0]
// for reg-imm instruction -> opcode : [31:26], rs : [25:21], rt : [20:16], imm : [15:0]
// for load instruction    -> opcode : [31:26], base/rs : [25:21], (destination reg)/rt : [20:16], offset : [15:0]
// for store instruction   -> opcode : [31:26], base/rs : [25:21], (data to store)/rt : [20:16], offset : [15:0]
// for branch instruction  -> opcode : [31:26], rs : [25:21], unused : [20:16], offset : [15:0]
// for halt instruction    -> opcode : [31:26], unused :[25:0]

module pipeline_MIPS32(
    input clk1,   // we are using two clocks to seperate pipeline stages and avoid race conditions in academic pipeline model
    input clk2);
    
    // latch between IF and ID stages
    reg [31:0] PC;           // to store the address of current instruction in the instruction memory(IM)
    reg [31:0] IF_ID_NPC;    // to store the address of next instruction -> stored in the IF_ID latch
    reg [31:0] IF_ID_IR;     // instruction register(IR) stores the instruction(in binary nos) : it is a part of the IF_ID latch, hence the name IF_ID_IR

    // latch between ID and EX stages
    reg [31:0] ID_EX_IR;    // instruction register(IR) stores the instruction(in binary nos) : it is a part of the ID_EX latch, hence the name ID_EX_IR
    reg [31:0] ID_EX_NPC;   // stores the address of next instruction 
    reg [31:0] ID_EX_A;     // stores the value of A(rs), decoded from the instruction
    reg [31:0] ID_EX_B;     // stores the value of B(rt), decoded from the instruction
    reg [31:0] ID_EX_Imm;   // stores the immediate value, decoded from the instruction, all these values are fetched assuming that the instruction is of such type, this saves time, the ones that aren't needed can be discarded
    reg [2:0]  ID_EX_Type;  // stoes the type of instruction -> based on opcode, later we've used parameters, this helps us in knowing which variabes are needed(from rs(rs1), rt(rs2), rd, imm) and what operation has to be done

    // latch between EX and MEM stages
    reg [31:0] EX_MEM_IR;       // stores the instruction(forwarded from previous latch)  
    reg [31:0] EX_MEM_ALU_out;  // stores the output of the alu
    reg [2:0]  EX_MEM_Type;     // stores the type of instruction(decoded from opcode), forwarded from the previous latch 
    reg [31:0] EX_MEM_B;        // stores the value of B, used in store instruction, where the value of B(rt) has to be stored in the data memory(DM)
    reg EX_MEM_cond;

    // latch between MEM and WB stages
    reg [31:0] MEM_WB_IR;       // stores the instruction(forwarded from previous latch) -> if not forwarded, IR changes, because new instruction will already be fetched
    reg [31:0] MEM_WB_ALU_out;  // stores the result of ALU operation
    reg [31:0] MEM_WB_LMD;      // stores the value that needs to be loaded from data memory into a register(load memory data)
    reg [2:0]  MEM_WB_Type;     // stores the instruction type
    
    // Memory
    reg [31:0] Reg [0:31];    // 32 x 32 register file : a total of 32 registers, each of a size 32-bits, these are the 32 main registers
    reg [31:0] IM [0:511];    // 32 x 512 instruction memory : a total of 512 registers, each of size 32-bits : this is where the PC points, stores all the instructions
    reg [31:0] DM [0:511];    // 32 x 512 data memory : a total of 512 register, each of size 32-bits : this is where the data is stored(used in load and store instructions) -> in load instruction, the data is read from the memory, and in case of store, it is written

    // parameters for all arithmetic and logical operartions
    parameter ADD   = 6'b000000;  
    parameter SUB   = 6'b000001;
    parameter AND   = 6'b000010;
    parameter OR    = 6'b000011;
    parameter SLT   = 6'b000100;
    parameter MUL   = 6'b000101;
    parameter HLT   = 6'b111111;
    parameter LW    = 6'b001000;
    parameter SW    = 6'b001001;
    parameter ADDI  = 6'b001010;
    parameter SUBI  = 6'b001011;
    parameter SLTI  = 6'b001100;
    parameter BNEQZ = 6'b001101;
    parameter BEQZ  = 6'b001110;

    // paramters for the type of operation
    parameter RR_ALU = 3'b000;   // register - register operation
    parameter RI_ALU = 3'b001;   // register - immediate operation
    parameter LOAD   = 3'b010;   // load operaion
    parameter STORE  = 3'b011;   // store operation
    parameter BRANCH = 3'b100;   // branch operation
    parameter HALT   = 3'b101;   // halt operation

    
    reg HALTED;           // flag for checking halted condition, if 1 -> instructions below the current should not be considered
    reg TAKEN_BRANCH;     // flag fo check if the instruction is of branch type -> if so, NPC and PC will point to the corresponding address

    
    // IF stage
    always @(posedge clk1) begin
        if (!HALTED) begin                                                     // checks the halted flag, if 1 -> instruction won't be considered
            
            if (((EX_MEM_IR[31:26] == BEQZ) && (EX_MEM_cond == 1'b1)) ||       // this condition checks if the type is branch and corresponding conditions for BEQ(==0) and BNEQ(!=0), if so, NPC will be ALUout (recieved after EX stage, hence from the latch EX_MEM : EX_MEM_ALUout)
                ((EX_MEM_IR[31:26] == BNEQZ) && (EX_MEM_cond == 1'b0))) begin
                IF_ID_IR     <= IM[EX_MEM_ALU_out];                            // instruction is fetched from instruction memory
                TAKEN_BRANCH <= 1'b1;                                          // flag is set to 1, if not, instuctions below this will get executed
                IF_ID_NPC    <= EX_MEM_ALU_out;
                PC           <= EX_MEM_ALU_out; 
            end

            else begin
                IF_ID_IR  <= IM[PC];           // instruction is loaded into the IR(present in the IF_ID latch)
                IF_ID_NPC <= PC + 1;           // normal condition, points to the next address, we have assumed the memory to be word addressable
                PC        <= PC + 1;
            end

        end
    end

    
    // ID stage
    always @(posedge clk2) begin
        if (!HALTED) begin                              // checks the halted flag
            if (IF_ID_IR[25:21] == 5'b00000)            // decoding the address of rs
                ID_EX_A <= 0;                           // reg r0 is hardwired to 0
            else
                ID_EX_A <= Reg[IF_ID_IR[25:21]];


            if (IF_ID_IR[20:16] == 5'b00000)             // decoding the address of rt
                ID_EX_B <= 0;                            // reg r0 is hardwired to 0
            else
                ID_EX_B <= Reg[IF_ID_IR[20:16]];

            ID_EX_Imm <= {{16{IF_ID_IR[15]}}, IF_ID_IR[15:0]};      // decoding the value of immediate
            ID_EX_IR  <= IF_ID_IR;                                  // forwarding IR of current instruction to the next stage
            ID_EX_NPC <= IF_ID_NPC;                                 // forwarding NPC to next latch

            case (IF_ID_IR[31:26])                                     // decoding the type of instruction based on the parameters set, simplifies our work in EX stage
                ADD, SUB, AND, OR, SLT, MUL : ID_EX_Type <= RR_ALU;
                ADDI, SUBI, SLTI            : ID_EX_Type <= RI_ALU;
                LW                          : ID_EX_Type <= LOAD;
                SW                          : ID_EX_Type <= STORE;
                BNEQZ, BEQZ                 : ID_EX_Type <= BRANCH;
                HLT                         : ID_EX_Type <= HALT;
                default                     : ID_EX_Type <= HALT;
            endcase 
        end
    end

    
    // EX stage
    always @(posedge clk1) begin
        if(!HALTED) begin
            EX_MEM_IR    <= ID_EX_IR;     // forwarding IR to next latch
            EX_MEM_Type  <= ID_EX_Type;   // forwarding instruction type to next latch : will be used as control signal during MEM stage
            TAKEN_BRANCH <= 1'b0;         // set high for a previous instruction, so it should be cleared

            case (ID_EX_Type)
                
                RR_ALU : begin                                           // if the operation is of reg-reg type
                    case (ID_EX_IR[31:26])
                        ADD : EX_MEM_ALU_out <= ID_EX_A + ID_EX_B;
                        SUB : EX_MEM_ALU_out <= ID_EX_A - ID_EX_B;
                        AND : EX_MEM_ALU_out <= ID_EX_A & ID_EX_B;
                        OR  : EX_MEM_ALU_out <= ID_EX_A | ID_EX_B;
                        SLT : EX_MEM_ALU_out <= ID_EX_A < ID_EX_B;
                        MUL : EX_MEM_ALU_out <= ID_EX_A * ID_EX_B;
                        default : EX_MEM_ALU_out <= 32'hxxxxxxxx;
                    endcase 
                end

                RI_ALU : begin                                           // if the operation is of reg-imm type
                    case (ID_EX_IR[31:26])
                        ADDI : EX_MEM_ALU_out <= ID_EX_A + ID_EX_Imm;
                        SUBI : EX_MEM_ALU_out <= ID_EX_A - ID_EX_Imm;
                        SLTI : EX_MEM_ALU_out <= ID_EX_A < ID_EX_Imm;
                        default : EX_MEM_ALU_out <= 32'hxxxxxxxx;
                    endcase 
                end  

                LOAD, STORE : begin                                      // if the operation is of load or store type
                    EX_MEM_ALU_out <= ID_EX_A + ID_EX_Imm;
                    EX_MEM_B       <=ID_EX_B;
                end 

                BRANCH : begin                                           // if the operation is of branch type
                    EX_MEM_ALU_out <= ID_EX_NPC + ID_EX_Imm;
                    EX_MEM_cond    <= (ID_EX_A == 0);
                end

            endcase


        end
    end

    
    // MEM stage
    always @(posedge clk2) begin                   
        MEM_WB_IR   <= EX_MEM_IR;           // forwarding the instruction to next latch
        MEM_WB_Type <= EX_MEM_Type;         // forwarding the instruction type

        case (EX_MEM_Type)
            RR_ALU, RI_ALU : MEM_WB_ALU_out <= EX_MEM_ALU_out;        // simply forward the result of ALU
            LOAD           : MEM_WB_LMD     <= DM[EX_MEM_ALU_out];    // load the data from DM(data memory) into a temporary reg LDM(load data memory), present in MEM_WB latch
            STORE          : begin            
                if (TAKEN_BRANCH == 0)                     // writing into the specified location, only if branch is not taken
                    DM[EX_MEM_ALU_out]  <= EX_MEM_B;
            end
        endcase
  
    end

    
    // WB stage
    always @(posedge clk1) begin                               
        if (TAKEN_BRANCH == 0) begin          // write back is done only if the branch is not taken
            case (MEM_WB_Type)
                RR_ALU : Reg[MEM_WB_IR[15:11]] <= MEM_WB_ALU_out;    // for reg-reg type, destination is rd -> IR[15:11]
                RI_ALU : Reg[MEM_WB_IR[20:16]] <= MEM_WB_ALU_out;    // for reg-imm type, destination is rt(rs2) -> IR[20:16]
                LOAD   : Reg[MEM_WB_IR[20:16]] <= MEM_WB_LMD;        // for load instruction, destination is rt(rs2) -> IR[20:16]
                HALT   : HALTED <= 1'b1;
            endcase
        end 
    end

endmodule




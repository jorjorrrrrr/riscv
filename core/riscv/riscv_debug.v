//-----------------------------------------------------------------
//                         RISC-V Core
//                            V1.0.1
//                     Ultra-Embedded.com
//                     Copyright 2014-2019
//
//                   admin@ultra-embedded.com
//
//                       License: BSD
//-----------------------------------------------------------------
//
// Copyright (c) 2014-2019, Ultra-Embedded.com
// All rights reserved.
// 
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions 
// are met:
//   - Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   - Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer 
//     in the documentation and/or other materials provided with the 
//     distribution.
//   - Neither the name of the author nor the names of its contributors 
//     may be used to endorse or promote products derived from this 
//     software without specific prior written permission.
// 
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT 
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR 
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR BE 
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR 
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF 
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR 
// BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF 
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF 
// THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF 
// SUCH DAMAGE.
//-----------------------------------------------------------------

//-----------------------------------------------------------------
//                       RISC-V debug controller
// Implements the hart side of the RISC-V debug spec 0.13.2 for the
// Hazard3 debug module (halt / resume / instruction injection):
//  - A halt request or the end of a single step is delivered through the
//    interrupt path (pseudo interrupt) so that the halt is precise.
//  - In debug mode instructions from the debug module replace the
//    fetched instruction stream; an injected instruction is complete
//    once it has issued and the pipeline has drained.
//  - Resume injects a fence.i first so that memory written by the
//    debugger is visible to instruction fetch.
//-----------------------------------------------------------------
module riscv_debug
//-----------------------------------------------------------------
// Ports
//-----------------------------------------------------------------
(
    // Inputs
     input           clk_i
    ,input           rst_i
    ,input           dm_halt_req_i
    ,input           dm_resume_req_i
    ,input  [ 31:0]  dm_instr_i
    ,input           dm_instr_vld_i
    ,input           debug_mode_i
    ,input           dcsr_step_i
    ,input           pipe_empty_i
    ,input           issue_i
    ,input           inject_accept_i
    ,input           caught_exception_i
    ,input           caught_ebreak_i

    // Outputs
    ,output          dm_halted_o
    ,output          dm_running_o
    ,output          dm_instr_rdy_o
    ,output          dm_caught_exception_o
    ,output          dm_caught_ebreak_o
    ,output          halt_req_o
    ,output [  2:0]  halt_cause_o
    ,output          resume_o
    ,output          inject_valid_o
    ,output [ 31:0]  inject_instr_o
    ,output          issue_hold_o
);

localparam INST_FENCE_I = 32'h0000100f;

localparam STATE_W        = 4;
localparam STATE_RUN      = 4'd0;
localparam STATE_STEP     = 4'd1;  // one instruction issued, waiting for it to drain
localparam STATE_STEP_REQ = 4'd2;  // raise halt request, then release issue
localparam STATE_IDLE     = 4'd3;  // halted, waiting for work
localparam STATE_INJECT   = 4'd4;  // instruction presented to decode
localparam STATE_WAIT     = 4'd5;  // wait for issue + pipeline drain
localparam STATE_DONE     = 4'd6;  // report completion to the debug module
localparam STATE_FENCE    = 4'd7;  // resume: inject fence.i
localparam STATE_FENCE_W  = 4'd8;
localparam STATE_RESUME   = 4'd9;
localparam STATE_DONE_EB1 = 4'd10; // ebreak: rdy first, caught_ebreak two cycles later
localparam STATE_DONE_EB2 = 4'd11;

reg [STATE_W-1:0] state_q;
reg [31:0]        instr_q;
reg               issued_q;
reg               exc_q;
reg               ebreak_q;
reg               step_armed_q;
reg [1:0]         step_cnt_q;
reg               rdy_q;
reg               caught_exc_out_q;
reg               caught_ebrk_out_q;
reg [1:0]         quiet_q;

//-----------------------------------------------------------------
// State machine
//-----------------------------------------------------------------
always @ (posedge clk_i or posedge rst_i)
if (rst_i)
begin
    state_q           <= STATE_RUN;
    instr_q           <= 32'b0;
    issued_q          <= 1'b0;
    exc_q             <= 1'b0;
    ebreak_q          <= 1'b0;
    step_armed_q      <= 1'b0;
    step_cnt_q        <= 2'b0;
    rdy_q             <= 1'b0;
    caught_exc_out_q  <= 1'b0;
    caught_ebrk_out_q <= 1'b0;
    quiet_q           <= 2'b0;
end
else
begin
    rdy_q             <= 1'b0;
    caught_exc_out_q  <= 1'b0;
    caught_ebrk_out_q <= 1'b0;

    if (quiet_q != 2'b0)
        quiet_q <= quiet_q - 2'd1;

    // Exceptions reported by the CSR unit while an injected instruction runs
    if (caught_exception_i)
        exc_q <= 1'b1;
    if (caught_ebreak_i)
        ebreak_q <= 1'b1;
    if (issue_i && (state_q == STATE_INJECT || state_q == STATE_WAIT || state_q == STATE_FENCE || state_q == STATE_FENCE_W))
        issued_q <= 1'b1;

    case (state_q)
    //-----------------------------------------
    // RUN: not in debug mode
    //-----------------------------------------
    STATE_RUN :
    begin
        if (debug_mode_i)
        begin
            step_armed_q <= 1'b0;
            state_q      <= STATE_IDLE;
        end
        // First instruction after resuming with dcsr.step set has issued
        else if (step_armed_q && issue_i)
            state_q <= STATE_STEP;
    end
    //-----------------------------------------
    // STEP: block further issue until the stepped instruction has drained
    //-----------------------------------------
    STATE_STEP :
    begin
        if (debug_mode_i)
        begin
            step_armed_q <= 1'b0;
            state_q      <= STATE_IDLE;
        end
        else if (pipe_empty_i)
        begin
            step_cnt_q <= 2'd0;
            state_q    <= STATE_STEP_REQ;
        end
    end
    //-----------------------------------------
    // STEP_REQ: halt request (cause = step) is visible for a few cycles
    // before issue is released so the next instruction is interrupted
    //-----------------------------------------
    STATE_STEP_REQ :
    begin
        step_cnt_q <= step_cnt_q + 2'd1;
        if (debug_mode_i)
        begin
            step_armed_q <= 1'b0;
            state_q      <= STATE_IDLE;
        end
    end
    //-----------------------------------------
    // IDLE: halted
    //-----------------------------------------
    STATE_IDLE :
    begin
        exc_q    <= 1'b0;
        ebreak_q <= 1'b0;
        issued_q <= 1'b0;

        if (!debug_mode_i)
            state_q <= STATE_RUN;
        else if (dm_instr_vld_i && quiet_q == 2'b0)
        begin
            instr_q <= dm_instr_i;
            state_q <= STATE_INJECT;
        end
        else if (dm_resume_req_i && quiet_q == 2'b0)
        begin
            instr_q <= INST_FENCE_I;
            state_q <= STATE_FENCE;
        end
    end
    //-----------------------------------------
    // INJECT: hold the instruction at the decode input until accepted
    //-----------------------------------------
    STATE_INJECT :
    begin
        if (inject_accept_i)
            state_q <= STATE_WAIT;
    end
    //-----------------------------------------
    // WAIT: issued and pipeline drained
    //-----------------------------------------
    STATE_WAIT :
    begin
        if ((issued_q || exc_q || ebreak_q) && pipe_empty_i)
            state_q <= STATE_DONE;
    end
    //-----------------------------------------
    // DONE: tell the debug module
    //-----------------------------------------
    STATE_DONE :
    begin
        // An exception is reported instead of completion
        if (exc_q)
        begin
            caught_exc_out_q <= 1'b1;
            exc_q            <= 1'b0;
            ebreak_q         <= 1'b0;
            issued_q         <= 1'b0;
            quiet_q          <= 2'd3;
            state_q          <= STATE_IDLE;
        end
        // The debug module expects rdy for an ebreak first, caught_ebreak after
        else if (ebreak_q)
        begin
            rdy_q            <= 1'b1;
            state_q          <= STATE_DONE_EB1;
        end
        else
        begin
            rdy_q            <= 1'b1;
            issued_q         <= 1'b0;
            quiet_q          <= 2'd3;
            state_q          <= STATE_IDLE;
        end
    end
    STATE_DONE_EB1 :
        state_q <= STATE_DONE_EB2;
    STATE_DONE_EB2 :
    begin
        caught_ebrk_out_q    <= 1'b1;
        ebreak_q             <= 1'b0;
        exc_q                <= 1'b0;
        issued_q             <= 1'b0;
        quiet_q              <= 2'd3;
        state_q              <= STATE_IDLE;
    end
    //-----------------------------------------
    // Resume: fence.i, then leave debug mode
    //-----------------------------------------
    STATE_FENCE :
    begin
        if (inject_accept_i)
            state_q <= STATE_FENCE_W;
    end
    STATE_FENCE_W :
    begin
        if (issued_q && pipe_empty_i)
            state_q <= STATE_RESUME;
    end
    STATE_RESUME :
    begin
        step_armed_q <= dcsr_step_i;
        state_q      <= STATE_RUN;
    end
    default :
        state_q <= STATE_RUN;
    endcase
end

//-----------------------------------------------------------------
// Outputs
//-----------------------------------------------------------------
assign dm_halted_o           = debug_mode_i;
assign dm_running_o          = ~debug_mode_i;
assign dm_instr_rdy_o        = rdy_q;
assign dm_caught_exception_o = caught_exc_out_q;
assign dm_caught_ebreak_o    = caught_ebrk_out_q;

// Halt request: from the debug module, or at the end of a single step
wire step_halt_w = (state_q == STATE_STEP_REQ);
assign halt_req_o   = (dm_halt_req_i && !debug_mode_i) || step_halt_w;
assign halt_cause_o = step_halt_w ? 3'd4 : 3'd3;

assign resume_o         = (state_q == STATE_RESUME);
assign inject_valid_o   = (state_q == STATE_INJECT) || (state_q == STATE_FENCE);
assign inject_instr_o   = instr_q;
// Block issue after the stepped instruction, until the halt request is visible
assign issue_hold_o     = (state_q == STATE_STEP) || (state_q == STATE_STEP_REQ && step_cnt_q < 2'd2);

endmodule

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
//                          RISC-V AMO unit
// Sits between the LSU and the MMU / data cache and implements the
// 'A' extension (LR.W, SC.W and the AMO*.W read-modify-write ops).
// Normal loads / stores / cache maintenance requests pass straight
// through. An atomic request is expanded into a load, an ALU
// operation and a store on the downstream port while the LSU waits
// for its (single) response. The core is single hart, so no other
// agent can intervene between the load and the store.
//-----------------------------------------------------------------
module riscv_amo
(
    // Inputs
     input           clk_i
    ,input           rst_i
    ,input  [ 31:0]  lsu_in_addr_i
    ,input  [ 31:0]  lsu_in_data_wr_i
    ,input           lsu_in_rd_i
    ,input  [  3:0]  lsu_in_wr_i
    ,input           lsu_in_cacheable_i
    ,input  [ 10:0]  lsu_in_req_tag_i
    ,input           lsu_in_invalidate_i
    ,input           lsu_in_writeback_i
    ,input           lsu_in_flush_i
    ,input  [  5:0]  lsu_in_amo_i
    ,input  [ 31:0]  lsu_out_data_rd_i
    ,input           lsu_out_accept_i
    ,input           lsu_out_ack_i
    ,input           lsu_out_error_i
    ,input  [ 10:0]  lsu_out_resp_tag_i
    ,input           lsu_out_load_fault_i
    ,input           lsu_out_store_fault_i

    // Outputs
    ,output [ 31:0]  lsu_in_data_rd_o
    ,output          lsu_in_accept_o
    ,output          lsu_in_ack_o
    ,output          lsu_in_error_o
    ,output [ 10:0]  lsu_in_resp_tag_o
    ,output          lsu_in_load_fault_o
    ,output          lsu_in_store_fault_o
    ,output [ 31:0]  lsu_out_addr_o
    ,output [ 31:0]  lsu_out_data_wr_o
    ,output          lsu_out_rd_o
    ,output [  3:0]  lsu_out_wr_o
    ,output          lsu_out_cacheable_o
    ,output [ 10:0]  lsu_out_req_tag_o
    ,output          lsu_out_invalidate_o
    ,output          lsu_out_writeback_o
    ,output          lsu_out_flush_o
);

//-----------------------------------------------------------------
// Definitions
//-----------------------------------------------------------------
localparam AMO_ADD   = 5'b00000;
localparam AMO_SWAP  = 5'b00001;
localparam AMO_LR    = 5'b00010;
localparam AMO_SC    = 5'b00011;
localparam AMO_XOR   = 5'b00100;
localparam AMO_OR    = 5'b01000;
localparam AMO_AND   = 5'b01100;
localparam AMO_MIN   = 5'b10000;
localparam AMO_MAX   = 5'b10100;
localparam AMO_MINU  = 5'b11000;
localparam AMO_MAXU  = 5'b11100;

localparam STATE_W        = 3;
localparam STATE_IDLE     = 3'd0;
localparam STATE_RD       = 3'd1;
localparam STATE_RD_WAIT  = 3'd2;
localparam STATE_WR       = 3'd3;
localparam STATE_WR_WAIT  = 3'd4;
localparam STATE_RESP     = 3'd5;

//-----------------------------------------------------------------
// Registers
//-----------------------------------------------------------------
reg [STATE_W-1:0] state_q;
reg [31:0]        addr_q;
reg [31:0]        data_q;
reg [4:0]         op_q;
reg               cacheable_q;
reg [10:0]        tag_q;
reg [31:0]        old_q;
reg [31:0]        resp_data_q;
reg               resp_error_q;
reg               resp_load_fault_q;
reg               resp_store_fault_q;
reg               resv_valid_q;
reg [31:0]        resv_addr_q;

wire idle_w    = (state_q == STATE_IDLE);
wire amo_req_w = lsu_in_rd_i && lsu_in_amo_i[5];

wire resv_hit_w = resv_valid_q && (resv_addr_q == lsu_in_addr_i);

//-----------------------------------------------------------------
// AMO ALU
//-----------------------------------------------------------------
wire lt_signed_w   = ($signed(old_q) < $signed(data_q));
wire lt_unsigned_w = (old_q < data_q);

reg [31:0] amo_result_r;

always @ *
begin
    case (op_q)
    AMO_ADD  : amo_result_r = old_q + data_q;
    AMO_XOR  : amo_result_r = old_q ^ data_q;
    AMO_OR   : amo_result_r = old_q | data_q;
    AMO_AND  : amo_result_r = old_q & data_q;
    AMO_MIN  : amo_result_r = lt_signed_w   ? old_q  : data_q;
    AMO_MAX  : amo_result_r = lt_signed_w   ? data_q : old_q;
    AMO_MINU : amo_result_r = lt_unsigned_w ? old_q  : data_q;
    AMO_MAXU : amo_result_r = lt_unsigned_w ? data_q : old_q;
    default  : amo_result_r = data_q; // AMOSWAP, SC
    endcase
end

//-----------------------------------------------------------------
// State machine
//-----------------------------------------------------------------
always @ (posedge clk_i or posedge rst_i)
if (rst_i)
begin
    state_q            <= STATE_IDLE;
    addr_q             <= 32'b0;
    data_q             <= 32'b0;
    op_q               <= 5'b0;
    cacheable_q        <= 1'b0;
    tag_q              <= 11'b0;
    old_q              <= 32'b0;
    resp_data_q        <= 32'b0;
    resp_error_q       <= 1'b0;
    resp_load_fault_q  <= 1'b0;
    resp_store_fault_q <= 1'b0;
    resv_valid_q       <= 1'b0;
    resv_addr_q        <= 32'b0;
end
else
begin
    case (state_q)
    //-----------------------------------------
    // IDLE: pass through, or capture an atomic request
    //-----------------------------------------
    STATE_IDLE :
    begin
        resp_error_q       <= 1'b0;
        resp_load_fault_q  <= 1'b0;
        resp_store_fault_q <= 1'b0;

        if (amo_req_w)
        begin
            addr_q      <= lsu_in_addr_i;
            data_q      <= lsu_in_data_wr_i;
            op_q        <= lsu_in_amo_i[4:0];
            cacheable_q <= lsu_in_cacheable_i;
            tag_q       <= lsu_in_req_tag_i;

            // Store conditional without a valid reservation fails without touching memory
            if (lsu_in_amo_i[4:0] == AMO_SC)
            begin
                if (resv_hit_w)
                    state_q <= STATE_WR;
                else
                begin
                    resp_data_q  <= 32'd1;
                    resv_valid_q <= 1'b0;
                    state_q      <= STATE_RESP;
                end
            end
            else
                state_q <= STATE_RD;
        end
    end
    //-----------------------------------------
    // RD: issue load, wait for accept
    //-----------------------------------------
    STATE_RD :
    begin
        if (lsu_out_accept_i)
            state_q <= STATE_RD_WAIT;
    end
    //-----------------------------------------
    // RD_WAIT: wait for load data
    //-----------------------------------------
    STATE_RD_WAIT :
    begin
        if (lsu_out_ack_i)
        begin
            old_q       <= lsu_out_data_rd_i;
            resp_data_q <= lsu_out_data_rd_i;

            if (lsu_out_error_i)
            begin
                resp_error_q       <= 1'b1;
                resp_load_fault_q  <= lsu_out_load_fault_i;
                resp_store_fault_q <= lsu_out_store_fault_i;
                state_q            <= STATE_RESP;
            end
            else if (op_q == AMO_LR)
            begin
                resv_valid_q <= 1'b1;
                resv_addr_q  <= addr_q;
                state_q      <= STATE_RESP;
            end
            else
                state_q <= STATE_WR;
        end
    end
    //-----------------------------------------
    // WR: issue store, wait for accept
    //-----------------------------------------
    STATE_WR :
    begin
        if (lsu_out_accept_i)
            state_q <= STATE_WR_WAIT;
    end
    //-----------------------------------------
    // WR_WAIT: wait for store completion
    //-----------------------------------------
    STATE_WR_WAIT :
    begin
        if (lsu_out_ack_i)
        begin
            // SC always clears the reservation, result 0 = success
            if (op_q == AMO_SC)
            begin
                resv_valid_q <= 1'b0;
                resp_data_q  <= 32'd0;
            end
            else
                resp_data_q  <= old_q;

            if (lsu_out_error_i)
            begin
                resp_error_q       <= 1'b1;
                resp_load_fault_q  <= lsu_out_load_fault_i;
                resp_store_fault_q <= lsu_out_store_fault_i;
            end

            state_q <= STATE_RESP;
        end
    end
    //-----------------------------------------
    // RESP: return result to the LSU
    //-----------------------------------------
    STATE_RESP :
    begin
        state_q <= STATE_IDLE;
    end
    default :
        state_q <= STATE_IDLE;
    endcase
end

//-----------------------------------------------------------------
// Downstream request mux
//-----------------------------------------------------------------
reg [31:0] lsu_out_addr_r;
reg [31:0] lsu_out_data_wr_r;
reg        lsu_out_rd_r;
reg [3:0]  lsu_out_wr_r;
reg        lsu_out_cacheable_r;
reg [10:0] lsu_out_req_tag_r;
reg        lsu_out_invalidate_r;
reg        lsu_out_writeback_r;
reg        lsu_out_flush_r;

always @ *
begin
    // Default: pass through
    lsu_out_addr_r       = lsu_in_addr_i;
    lsu_out_data_wr_r    = lsu_in_data_wr_i;
    lsu_out_rd_r         = lsu_in_rd_i;
    lsu_out_wr_r         = lsu_in_wr_i;
    lsu_out_cacheable_r  = lsu_in_cacheable_i;
    lsu_out_req_tag_r    = lsu_in_req_tag_i;
    lsu_out_invalidate_r = lsu_in_invalidate_i;
    lsu_out_writeback_r  = lsu_in_writeback_i;
    lsu_out_flush_r      = lsu_in_flush_i;

    // Atomic request is captured here and not forwarded as a plain load
    if (idle_w && amo_req_w)
        lsu_out_rd_r         = 1'b0;
    else if (!idle_w)
    begin
        lsu_out_addr_r       = addr_q;
        lsu_out_data_wr_r    = amo_result_r;
        lsu_out_rd_r         = (state_q == STATE_RD);
        lsu_out_wr_r         = (state_q == STATE_WR) ? 4'hF : 4'b0;
        lsu_out_cacheable_r  = cacheable_q;
        lsu_out_req_tag_r    = tag_q;
        lsu_out_invalidate_r = 1'b0;
        lsu_out_writeback_r  = 1'b0;
        lsu_out_flush_r      = 1'b0;
    end
end

assign lsu_out_addr_o       = lsu_out_addr_r;
assign lsu_out_data_wr_o    = lsu_out_data_wr_r;
assign lsu_out_rd_o         = lsu_out_rd_r;
assign lsu_out_wr_o         = lsu_out_wr_r;
assign lsu_out_cacheable_o  = lsu_out_cacheable_r;
assign lsu_out_req_tag_o    = lsu_out_req_tag_r;
assign lsu_out_invalidate_o = lsu_out_invalidate_r;
assign lsu_out_writeback_o  = lsu_out_writeback_r;
assign lsu_out_flush_o      = lsu_out_flush_r;

//-----------------------------------------------------------------
// Upstream response mux
//-----------------------------------------------------------------
wire resp_w = (state_q == STATE_RESP);

assign lsu_in_accept_o      = idle_w ? (amo_req_w ? 1'b1 : lsu_out_accept_i) : 1'b0;
assign lsu_in_ack_o         = idle_w ? lsu_out_ack_i         : resp_w;
assign lsu_in_data_rd_o     = resp_w ? resp_data_q           : lsu_out_data_rd_i;
assign lsu_in_error_o       = resp_w ? resp_error_q          : (idle_w && lsu_out_error_i);
assign lsu_in_resp_tag_o    = resp_w ? tag_q                 : lsu_out_resp_tag_i;
assign lsu_in_load_fault_o  = resp_w ? resp_load_fault_q     : lsu_out_load_fault_i;
assign lsu_in_store_fault_o = resp_w ? resp_store_fault_q    : lsu_out_store_fault_i;

endmodule

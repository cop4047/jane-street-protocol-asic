// Data objects: the bytes that the lanes of proto_race.sv have received, and the frames in which those of the leader leave the chip on a UART, 8N1.
//
//   AA 55 | DO_ID | SLOT | FLAGS | TS low, high | LEN | PAYLOAD, LEN bytes | CRC-8
//
//   FLAGS  0 the first frame since this slot has won, 1 the last one, 2 lane, 3 bytes were lost, 4 more than one object, 5 bad words since the last frame, 7:6 redundancy mode
//   TS     microseconds at 60 MHz, when the first object since the last frame was complete; in a first or last frame, when the slot has won or lost
//   CRC-8  polynomial 0x07, begins with 0, highest bit first, from DO_ID to the end of the payload
//
// Each lane writes into a ring of its own as if it had won already.  A good report makes its bytes valid, a bad one takes them back, and only the leader is
// ever sent, so the last 14 bytes from before the decision are not lost and nothing that was found bad gets out.  Objects that become valid while a frame is being sent
// go together into the next one: the frames get longer when the line is busy, and the share of the header smaller.
`default_nettype none

module do_stream (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              on,
    input  wire              off,
    // lanes, all from proto_race.sv
    input  wire  [1:0]       push,
    input  wire  [1:0][7:0]  push_d,
    input  wire  [1:0]       bad,
    input  wire  [1:0]       good,
    input  wire  [1:0]       works,
    input  wire  [1:0][1:0]  strip,
    input  wire  [1:0]       win,
    input  wire  [1:0]       trip,
    input  wire  [1:0]       clear,
    input  wire  [1:0]       lead,
    input  wire  [1:0]       drain,
    input  wire              leader,
    input  wire  [1:0][2:0]  slot,
    input  wire  [1:0][7:0]  do_id,
    input  wire  [1:0][1:0]  mode,
    output logic [1:0][4:0]  level,
    output logic [1:0]       cut,
    output logic [1:0]       drained,
    output logic [15:0]      now,           // microseconds at 60 MHz
    // UART
    input  wire              baud_we,
    input  wire  [7:0]       baud_d,        // clocks per bit, less one
    output logic             tx
);
    // ------------------------------------------------------------------ microseconds
    logic [5:0]  pre;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) {now, pre} <= '0;
        else if (pre == 6'd59) begin
            pre <= '0;
            now <= now + 16'd1;
        end else
            pre <= pre + 6'd1;

    // ------------------------------------------------------------------ rings
    logic             go, fix, pop, src;    // a frame begins; its contents are fixed; a byte of the payload is taken; lane of the frame
    logic             fixed;
    logic             pick;                 // lane that is served next
    logic [1:0][4:0]  ready;                // valid bytes
    logic [1:0][7:0]  head;
    logic [1:0]       want, first, lost, merged, errs;
    logic [1:0][15:0] ts;
    for (genvar l = 0; l < 2; l++) begin : g_ring
        logic [7:0] mem [0:15];
        logic [4:0] wp, cp, rp;             // next one to write, end of the valid ones, next one to send
        wire [4:0]  held = wp - rp;
        wire        begins = fix && (src == 1'(l));
        wire        keeps = (fix || fixed) && (src == 1'(l));      // what is being sent must not be lost: if the ring is full, the new byte is
        wire        add  = push[l] && !trip[l];
        wire        miss = add && (cut[l] || (keeps && held[4]));  // and so are the others of its object, or its CRC would pass for data
        wire        shed = add && !miss && !keeps && (held >= 5'd14);      // the oldest one goes at 14, so there is some room while the header is on the line
        wire        take = add && !miss;
        wire [4:0]  keep = wp - {3'd0, strip[l]};
        wire [4:0]  cp_n = works[l] ? keep : cp + 5'(shed && cp == rp);
        assign level[l] = wp - cp;
        assign ready[l] = cp - rp;
        assign head[l]  = mem[rp[3:0]];
        always_ff @(posedge clk)
            if (take) mem[wp[3:0]] <= push_d[l];
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin
                {wp, cp, rp, ts[l]} <= '0;
                {want[l], first[l], lost[l], merged[l], errs[l], cut[l]} <= '0;
            end else if (!on || off || clear[l] || (bad[l] && !lead[l])) begin
                {wp, cp, rp} <= '0;
                {want[l], first[l], lost[l], merged[l], errs[l], cut[l]} <= '0;
            end else begin
                rp <= rp + 5'(shed || (pop && src == 1'(l)));
                cp <= cp_n;
                wp <= (good[l] || bad[l] || trip[l]) ? cp_n : wp + 5'(take);
                want[l]   <= win[l] || works[l] || (want[l] && !begins);
                merged[l] <= !begins && (merged[l] || (works[l] && want[l]));
                first[l]  <= win[l] || (first[l] && !begins);
                errs[l]   <= bad[l] || (errs[l] && !begins);
                lost[l]   <= shed || miss || (lost[l] && !begins);
                cut[l]    <= miss || (cut[l] && !(good[l] || bad[l]));
                if (win[l] || trip[l] || (works[l] && (!want[l] || begins))) ts[l] <= now;
            end
    end

    // ------------------------------------------------------------------ frames
    logic        busy;
    logic [3:0]  idx;                       // byte of the frame: 0 to 7 header, 8 payload and CRC, 9 done
    logic [4:0]  left;                      // of the payload
    logic [5:0]  flags;
    logic [15:0] stamp;
    logic [7:0]  crc;
    logic [7:0]  baud, div;
    logic [3:0]  bits;                      // of this byte that are still to be sent, behind the one that is on the line
    logic [8:0]  sh;

    assign pick = drain[!leader] ? !leader : leader;               // a lane that has lost comes before the one that has won after it
    assign go   = on && !busy && (drain[pick] || (lead[pick] && want[pick]));
    wire   step = busy && (div == '0);
    wire   load = step && (bits == '0) && (idx != 4'd9);
    wire   done = step && (bits == '0) && (idx == 4'd9);
    assign fix   = load && (idx == 4'd3);    // as late as possible: LEN and the flags are behind it
    assign fixed = busy && (idx >= 4'd4);
    assign pop  = load && (idx == 4'd8) && (left != '0);
    assign drained = {done && flags[1] && src, done && flags[1] && !src};

    logic [7:0] data;
    always_comb
        case (idx)
            4'd0:    data = 8'hAA;
            4'd1:    data = 8'h55;
            4'd2:    data = do_id[src];
            4'd3:    data = {5'd0, slot[src]};
            4'd4:    data = {mode[src], flags};
            4'd5:    data = stamp[7:0];
            4'd6:    data = stamp[15:8];
            4'd7:    data = {3'd0, left};
            default: data = (left != '0) ? head[src] : crc;
        endcase

    function automatic logic [7:0] crc8(input logic [7:0] c, input logic [7:0] b);
        crc8 = c ^ b;
        for (int i = 0; i < 8; i++) crc8 = {crc8[6:0], 1'b0} ^ (crc8[7] ? 8'h07 : 8'h00);
    endfunction

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       baud <= 8'd19;    // 3 Mbaud at 60 MHz
        else if (baud_we) baud <= baud_d;

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            {busy, idx, left, flags, stamp, crc, div, bits, src} <= '0;
            sh <= '1;
        end else if (!on || off) begin
            busy <= 1'b0;
            sh   <= '1;
        end else if (go) begin
            busy  <= 1'b1;
            src   <= pick;
            {idx, crc, div, bits} <= '0;
        end else if (busy) begin
            div <= step ? baud : div - 8'd1;
            if (load) begin
                sh   <= {data, 1'b0};
                bits <= 4'd9;
                if (idx >= 4'd2) crc <= crc8(crc, data);
                if (fix) begin
                    left  <= ready[src];
                    stamp <= ts[src];
                    flags <= {errs[src], merged[src], lost[src], src, drain[src], first[src]};
                end
                if (pop) left <= left - 5'd1;
                else     idx  <= idx + 4'd1;
            end else if (done)
                busy <= 1'b0;
            else if (step) begin
                sh   <= {1'b1, sh[8:1]};
                bits <= bits - 4'd1;
            end
        end
    assign tx = sh[0];

`ifndef SYNTHESIS
    // everything that the tests compare with the model, in the order of pack_units() in tb/lockstep.py
    wire [91:0] dbg = {now, pre, busy, src, idx, left, flags, stamp, crc, baud, div, bits, sh};
    wire [73:0] dbg_rings = {g_ring[1].wp, g_ring[1].cp, g_ring[1].rp, ts[1], want[1], first[1], lost[1], merged[1], errs[1], cut[1],
                             g_ring[0].wp, g_ring[0].cp, g_ring[0].rp, ts[0], want[0], first[0], lost[0], merged[0], errs[0], cut[0]};
    wire        unused_dbg = &{1'b0, dbg, dbg_rings};
`endif
endmodule

`default_nettype wire

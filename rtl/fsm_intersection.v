// Educational virtual intersection controller (NOT safety-certified).
// Independent two-axis intersection. One green axis maximum at any time.
// All phase lengths are in tick_en pulses, not clock cycles.
module fsm_intersection #(
    parameter integer NORMAL_TICKS = 25,
    parameter integer YELLOW_TICKS = 3,
    parameter integer CLEAR_TICKS = 2,
    parameter integer RECOVERY_TICKS = 2
) (
    input wire clk, rst_n, tick_en,
    input wire request,
    input wire request_ew, // 1=E/W, 0=N/S
    output wire ns_green, ew_green,
    output wire ns_yellow, ew_yellow,
    output wire priority_granted,
    output reg [3:0] state
);
    localparam [3:0] NORMAL_NS = 4'd0, NORMAL_EW = 4'd1,
                     PENDING = 4'd2, YELLOW_NS = 4'd3,
                     YELLOW_EW = 4'd4, CLEARANCE = 4'd5,
                     PRIORITY_NS = 4'd6, PRIORITY_EW = 4'd7,
                     RECOVERY = 4'd8;
    reg [15:0] count;
    reg active_ew;     // normal phase held during PENDING
    reg yellow_ew;     // the phase being terminated

    assign ns_green = (state == NORMAL_NS) ||
                      (state == PENDING && !active_ew) ||
                      (state == PRIORITY_NS);
    assign ew_green = (state == NORMAL_EW) ||
                      (state == PENDING && active_ew) ||
                      (state == PRIORITY_EW);
    assign ns_yellow = (state == YELLOW_NS);
    assign ew_yellow = (state == YELLOW_EW);
    assign priority_granted = (state == PRIORITY_NS && request && !request_ew) ||
                              (state == PRIORITY_EW && request && request_ew);

    always @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        state <= NORMAL_NS; count <= 16'd0;
        active_ew <= 1'b0; yellow_ew <= 1'b0;
      end else if (tick_en) begin
        case (state)
          NORMAL_NS: begin
            active_ew <= 1'b0;
            if (request) begin
              count <= 0;
              if (!request_ew) state <= PRIORITY_NS;
              else state <= PENDING;
            end else if (count >= NORMAL_TICKS-1) begin
              state <= YELLOW_NS; count <= 0;
              yellow_ew <= 1'b0;
            end else count <= count+1'b1;
          end
          NORMAL_EW: begin
            active_ew <= 1'b1;
            if (request) begin
              count <= 0;
              if (request_ew) state <= PRIORITY_EW;
              else state <= PENDING;
            end else if (count >= NORMAL_TICKS-1) begin
              state <= YELLOW_EW; count <= 0;
              yellow_ew <= 1'b1;
            end else count <= count+1'b1;
          end
          PENDING: begin
            if (!request) begin
              state <= active_ew ? NORMAL_EW : NORMAL_NS;
            end else begin
              // Mandatory yellow before giving conflicting movement green.
              yellow_ew <= active_ew;
              state <= active_ew ? YELLOW_EW : YELLOW_NS;
            end
            count <= 0;
          end
          YELLOW_NS: begin
            if (count >= YELLOW_TICKS-1) begin
              state <= CLEARANCE; count <= 0;
            end else count <= count+1'b1;
          end
          YELLOW_EW: begin
            if (count >= YELLOW_TICKS-1) begin
              state <= CLEARANCE; count <= 0;
            end else count <= count+1'b1;
          end
          CLEARANCE: begin
            if (count >= CLEAR_TICKS-1) begin
              count <= 0;
              if (request) begin
                // Once ALL RED has elapsed, grant the requested axis.
                state <= request_ew ? PRIORITY_EW : PRIORITY_NS;
              end else begin
                active_ew <= !yellow_ew;
                state <= RECOVERY;
              end
            end else count <= count+1'b1;
          end
          PRIORITY_NS: begin
            count <= 0;
            if (!request || request_ew) begin
              state <= YELLOW_NS;
              yellow_ew <= 1'b0;
            end
          end
          PRIORITY_EW: begin
            count <= 0;
            if (!request || !request_ew) begin
              state <= YELLOW_EW;
              yellow_ew <= 1'b1;
            end
          end
          RECOVERY: begin
            if (count >= RECOVERY_TICKS-1) begin
              count <= 0;
              // A new request during recovery is handled on next tick.
              state <= active_ew ? NORMAL_EW : NORMAL_NS;
            end else count <= count+1'b1;
          end
          default: begin state <= NORMAL_NS; count <= 0; end
        endcase
      end
    end
endmodule

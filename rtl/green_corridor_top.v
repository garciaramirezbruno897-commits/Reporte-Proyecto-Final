// V4 academic simulation: KEY0 reset; KEY1 applies origin/dest or clears traffic.
module green_corridor_top #(
    parameter integer UART_DIV = 5208,
    parameter integer UART_PERIOD = 5000000,
    parameter integer TICK_DIV = 5000000,    // 50MHz/5e6 = 10 ticks/s
    parameter integer VEHICLE_TICKS = 20     // 2s per crossing (simulated)
) (
    input wire MAX10_CLK1_50,
    input wire [1:0] KEY,
    input wire [9:0] SW,
    output wire [9:0] LEDR,
    output wire [7:0] HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    input wire UART_RX,
    output wire UART_TX
);
    wire clk = MAX10_CLK1_50;
    wire rst_n = KEY[0];
    reg [1:0] key_sync;
    reg last_key1;
    reg key1_seen;
    wire press = last_key1 && !key_sync[1];

    reg [5:0] cfg_origin, cfg_dest;
    reg [447:0] cfg_weights;
    
    reg launch;
    wire command;
    wire [5:0] uart_origin, uart_dest;
    wire [447:0] uart_weights;

    always @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        key_sync <= 2'b11; last_key1 <= 1'b1;
        key1_seen <= 1'b0;
        cfg_origin <= 6'd0; cfg_dest <= 6'd63;
        cfg_weights <= {112{4'd1}};
        launch <= 1'b0;
      end else begin
        key_sync <= {key_sync[0], KEY[1]};
        last_key1 <= key_sync[1];
        if (press) key1_seen <= 1'b1;
        launch <= 1'b0;
        if (command) begin
          cfg_origin <= uart_origin; cfg_dest <= uart_dest;
          cfg_weights <= uart_weights; launch <= 1;
        end else if (press) begin
          case (SW[7:6])
            2'b00: cfg_origin <= SW[5:0];
            2'b01: cfg_dest <= SW[5:0];
            2'b10: cfg_weights <= {112{4'd1}};
            2'b11: begin end
          endcase
          launch <= 1'b1;
        end
      end
    end

    wire [63:0] route_mask, axis_mask;
    wire [111:0] edge_mask;
    wire [15:0] eta_cost;
    wire [6:0] route_hops;
    wire ready, route_valid, busy;
    reg [5:0] vehicle_node;
    wire [5:0] next_node;
    route_engine route_u (
      .clk(clk), .rst_n(rst_n), .start(launch),
      .origin(cfg_origin), .destination(cfg_dest),
      .edge_weights(cfg_weights), .edge_mask(edge_mask),
      .lookup_node(vehicle_node), .lookup_next(next_node),
      .route_mask(route_mask), .axis_mask(axis_mask),
      .eta_cost(eta_cost), .route_hops(route_hops),
      .ready(ready), .route_valid(route_valid), .busy(busy)
    );

    reg [22:0] divider;
    reg tick_en;
    always @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin divider <= 0; tick_en <= 0; end
      else if (divider == TICK_DIV-1) begin
        divider <= 0; tick_en <= 1;
      end else begin divider <= divider+1'b1; tick_en <= 0; end
    end

    reg started;
    reg vehicle_active, arrived;
    reg [15:0] vehicle_count;
    wire [63:0] requested_mask;
    wire [63:0] granted_mask;
    wire [63:0] green_ns_mask, green_ew_mask;

    // Request preemption for the current and next intersection only.
    // NEXT=63 is legal when the destination itself is node 63.
    genvar k;
    generate for(k=0;k<64;k=k+1) begin: CROSSINGS
      localparam [5:0] ID = k;
      wire requested = vehicle_active &&
         ((vehicle_node == ID) ||
          ((vehicle_node != cfg_dest) && (next_node == ID)));
      wire grant, ng, eg, ny, ey;
      wire [3:0] fsm_state;
      assign requested_mask[k] = requested;
      fsm_intersection fsm_u (
        .clk(clk), .rst_n(rst_n), .tick_en(tick_en),
        .request(requested), .request_ew(axis_mask[k]),
        .ns_green(ng), .ew_green(eg),
        .ns_yellow(ny), .ew_yellow(ey),
        .priority_granted(grant), .state(fsm_state)
      );
      assign granted_mask[k] = grant;
      assign green_ns_mask[k] = ng;
      assign green_ew_mask[k] = eg;
    end endgenerate

    // No vehicle moves into an intersection until its priority is granted.
    always @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        vehicle_node <= 6'd0; vehicle_active <= 0;
        started <= 0; arrived <= 0; vehicle_count <= 0;
      end else if (launch) begin
        vehicle_node <= cfg_origin; vehicle_active <= 0;
        started <= 0; arrived <= 0; vehicle_count <= 0;
      end else if (ready && !started) begin
        started <= 1;
        vehicle_node <= cfg_origin;
        if (route_valid && cfg_origin != cfg_dest)
          vehicle_active <= 1;
        else begin
          vehicle_active <= 0;
          arrived <= route_valid && (cfg_origin == cfg_dest);
        end
      end else if (tick_en && vehicle_active) begin
        if (vehicle_count >= VEHICLE_TICKS-1) begin
          if (granted_mask[next_node]) begin
            vehicle_count <= 0;
            vehicle_node <= next_node;
            if (next_node == cfg_dest) begin
              arrived <= 1;
              vehicle_active <= 0;
            end
          end
          // Otherwise keep waiting for a safely granted green.
        end else vehicle_count <= vehicle_count+1'b1;
      end
    end

    // LEDs: 9 KEY1 detected since reset; 8:7 mirror SW[7:6]; 6 reset released.
    // 0 ready; 1 valid; 2 busy; 3 driving; 4 arrived; 5 no-route.
    assign LEDR = {key1_seen, SW[7:6], rst_n, (ready && !route_valid), arrived,
                   vehicle_active, busy, route_valid, ready};

    // Six HEX: [5:4] origin in HEX, [3:2] destination in HEX,
    // [1:0] ETA in decimal cost units. EE => impossible route.
    wire [7:0] shown_eta = (eta_cost > 16'd99) ? 8'd99 : eta_cost[7:0];
    wire [3:0] eta_tens = (ready && route_valid) ? (shown_eta / 8'd10) : 4'hE;
    wire [3:0] eta_ones = (ready && route_valid) ? (shown_eta % 8'd10) : 4'hE;
    hex7seg disp5(.value({2'b00,cfg_origin[5:4]}), .segments(HEX5));
    hex7seg disp4(.value(cfg_origin[3:0]), .segments(HEX4));
    hex7seg disp3(.value({2'b00,cfg_dest[5:4]}), .segments(HEX3));
    hex7seg disp2(.value(cfg_dest[3:0]), .segments(HEX2));
    hex7seg disp1(.value(eta_tens), .segments(HEX1));
    hex7seg disp0(.value(eta_ones), .segments(HEX0));

    // 88 byte payload: origin,dest,vehicle,flags,cost LE,hops,version,
    // route edges (14 bytes), requested nodes (8), weights (56), zero padding (2).
    wire [703:0] packet = {16'd0,cfg_weights,requested_mask,edge_mask,8'd4,
      1'b0,route_hops,eta_cost,2'b0,LEDR[5:0],2'b0,vehicle_node,2'b0,cfg_dest,2'b0,cfg_origin};
    uart_link #(.DIV(UART_DIV),.PERIOD(UART_PERIOD)) link(
      .clk(clk),.rst_n(rst_n),.rx(UART_RX),.tx(UART_TX),.telemetry(packet),
      .command(command),.origin(uart_origin),.dest(uart_dest),.weights(uart_weights));
endmodule

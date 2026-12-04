// 64 parallel PEs on an 8x8 undirected grid with bidirectional street costs.
// For each configuration, START invalidates all previous route data.
// 63 relaxation clock cycles + initialization + up to 64 backtrack cycles.
// Notes: simulation costs are abstract (NOT physical minutes or seconds).
module route_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire [5:0]  origin,
    input  wire [5:0]  destination,
    input wire [447:0] edge_weights,
    output reg [111:0] edge_mask,
    input  wire [5:0]  lookup_node,
    output wire [5:0]  lookup_next,  // 63 = no successor (see valid mask)
    output reg  [63:0] route_mask,
    output reg  [63:0] axis_mask,    // 1 = east/west, 0 = north/south
    output reg  [15:0] eta_cost,
    output reg  [6:0]  route_hops,
    output reg         ready,
    output reg         route_valid,
    output reg         busy
);
    localparam [15:0] INF = 16'h3fff;
    localparam [1:0] S_IDLE = 2'd0, S_RELAX = 2'd1,
                     S_BACK = 2'd2, S_DONE = 2'd3;
    reg [1:0] state;
    reg [5:0] rounds;
    reg [5:0] current;
    reg [15:0] dist [0:63];
    reg [5:0] parent [0:63];
    reg [5:0] successor [0:63];
    wire [15:0] candidate_dist [0:63];
    wire [5:0] candidate_parent [0:63];

    assign lookup_next = successor[lookup_node];

    genvar g;
    generate
      for (g=0; g<64; g=g+1) begin: NODES
        localparam [5:0] NN = (g >= 8)  ? g-8 : 0;
        localparam [5:0] SS = (g < 56)  ? g+8 : 0;
        localparam [5:0] WW = ((g%8) != 0) ? g-1 : 0;
        localparam [5:0] EE = ((g%8) != 7) ? g+1 : 0;
        localparam [5:0] ID = g;
        wire [3:0] nc,sc,wc,ec;
        if(g>=8) assign nc=edge_weights[4*(56+g-8)+:4]; else assign nc=0;
        if(g<56) assign sc=edge_weights[4*(56+g)+:4]; else assign sc=0;
        if(g%8!=0) assign wc=edge_weights[4*((g/8)*7+g%8-1)+:4]; else assign wc=0;
        if(g%8!=7) assign ec=edge_weights[4*((g/8)*7+g%8)+:4]; else assign ec=0;
        pe_node #(
          .NODE_ID(ID), .HAS_N(g>=8), .HAS_S(g<56),
          .HAS_W((g%8)!=0), .HAS_E((g%8)!=7),
          .ID_N(NN), .ID_S(SS), .ID_W(WW), .ID_E(EE)
        ) pe (
          .self_dist(dist[g]), .self_parent(parent[g]),
          .n_dist(dist[NN]), .s_dist(dist[SS]),
          .w_dist(dist[WW]), .e_dist(dist[EE]),
          .n_cost(nc),.s_cost(sc),.w_cost(wc),.e_cost(ec),
          .next_dist(candidate_dist[g]),
          .next_parent(candidate_parent[g])
        );
      end
    endgenerate

    integer i;
    reg [5:0] previous;
    reg move_is_ew;
    always @* begin
        previous = parent[current];
        move_is_ew = (current[5:3] == previous[5:3]);
    end

    always @(posedge clk or negedge rst_n) begin
      if (!rst_n) begin
        state <= S_IDLE; rounds <= 6'd0; current <= 6'd0;
        eta_cost <= 16'd0; route_hops <= 7'd0;
        ready <= 1'b0; route_valid <= 1'b0; busy <= 1'b0;
        route_mask <= 64'd0; axis_mask <= 64'd0; edge_mask <= 0;
        for (i=0; i<64; i=i+1) begin
          dist[i] <= INF;
          parent[i] <= i;
          successor[i] <= 6'd63;
        end
      end else if (start) begin
        state <= S_RELAX; rounds <= 6'd0; current <= destination;
        eta_cost <= 16'd0; route_hops <= 7'd0;
        ready <= 1'b0; route_valid <= 1'b0; busy <= 1'b1;
        route_mask <= 64'd0; axis_mask <= 64'd0; edge_mask <= 0;
        for (i=0; i<64; i=i+1) begin
          // Intersections remain open; streets can be closed.
          dist[i] <= (i == origin) ? 16'd0 : INF;
          parent[i] <= i;
          successor[i] <= 6'd63;
        end
      end else begin
        case (state)
          S_IDLE: begin end
          S_RELAX: begin
            for (i=0; i<64; i=i+1) begin
              dist[i] <= candidate_dist[i];
              parent[i] <= candidate_parent[i];
            end
            if (rounds == 6'd62) begin
              // The distance after the 63rd round is visible NEXT cycle.
              state <= S_BACK;
            end else rounds <= rounds + 6'd1;
          end
          S_BACK: begin
            // Distances have already converged before entering S_BACK.
            if (dist[destination] == INF || route_hops >= 7'd63 && current != origin) begin
              route_valid <= 1'b0; eta_cost <= 16'd0;
              route_mask <= 64'd0;
              ready <= 1'b1; busy <= 1'b0; state <= S_DONE;
            end else if (current == origin) begin
              route_mask[current] <= 1'b1;
              eta_cost <= dist[destination];
              route_valid <= 1'b1; ready <= 1'b1;
              busy <= 1'b0; state <= S_DONE;
            end else if (previous == current || dist[previous] == INF) begin
              route_valid <= 1'b0; eta_cost <= 16'd0;
              route_mask <= 64'd0;
              ready <= 1'b1; busy <= 1'b0; state <= S_DONE;
            end else begin
              route_mask[current] <= 1'b1;
              axis_mask[current] <= move_is_ew;
              axis_mask[previous] <= move_is_ew;
              successor[previous] <= current;
              if(move_is_ew) edge_mask[(current[5:3]*7)+((current<previous)?current[2:0]:previous[2:0])] <= 1;
              else edge_mask[56+((current<previous)?current:previous)] <= 1;
              current <= previous;
              route_hops <= route_hops + 7'd1;
            end
          end
          S_DONE: begin end
          default: state <= S_IDLE;
        endcase
      end
    end
endmodule

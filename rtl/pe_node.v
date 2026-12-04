// Green Corridor - Synchronous Bellman-Ford processing element.
// Cost is paid when traversing a street; 0 denotes closed.
module pe_node #(
    parameter [5:0] NODE_ID = 6'd0,
    parameter HAS_N = 0, HAS_S = 0, HAS_W = 0, HAS_E = 0,
    parameter [5:0] ID_N = 6'd0, ID_S = 6'd0,
    parameter [5:0] ID_W = 6'd0, ID_E = 6'd0
) (
    input  wire [15:0] self_dist, n_dist, s_dist, w_dist, e_dist,
    input  wire [5:0]  self_parent,
    input wire [3:0] n_cost,w_cost,e_cost,s_cost,
    output reg  [15:0] next_dist,
    output reg  [5:0]  next_parent
);
    localparam [15:0] INF = 16'h3fff;
    always @* begin
        next_dist   = self_dist;
        next_parent = self_parent;
        begin
            // Strictly-less comparisons: deterministic tie breaking and
            // no predecessor changes if the distance has already converged.
            if (HAS_N && n_cost != 0 && n_dist != INF && n_dist + {12'd0,n_cost} < next_dist) begin
                next_dist = n_dist + {12'd0,n_cost};
                next_parent = ID_N;
            end
            if (HAS_W && w_cost != 0 && w_dist != INF && w_dist + {12'd0,w_cost} < next_dist) begin
                next_dist = w_dist + {12'd0,w_cost};
                next_parent = ID_W;
            end
            if (HAS_E && e_cost != 0 && e_dist != INF && e_dist + {12'd0,e_cost} < next_dist) begin
                next_dist = e_dist + {12'd0,e_cost};
                next_parent = ID_E;
            end
            if (HAS_S && s_cost != 0 && s_dist != INF && s_dist + {12'd0,s_cost} < next_dist) begin
                next_dist = s_dist + {12'd0,s_cost};
                next_parent = ID_S;
            end
        end
    end
endmodule

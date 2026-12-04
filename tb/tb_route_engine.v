`timescale 1ns/1ps
module tb_route_engine;
  reg clk = 0;
  always #10 clk = ~clk;
  reg rst_n=0, start=0;
  reg [5:0] origin=0, destination=63, lookup_node=0;
  reg [447:0] edge_weights={112{4'd1}}; wire [111:0] edge_mask;
  wire [5:0] lookup_next;
  wire [63:0] route_mask, axis_mask;
  wire [15:0] eta_cost;
  wire [6:0] route_hops;
  wire ready, route_valid, busy;
  integer step, r1, c1, r2, c2;
  reg [5:0] node;
  reg [63:0] visited;
  route_engine dut (
    .clk(clk), .rst_n(rst_n), .start(start),
    .origin(origin), .destination(destination),
    .edge_weights(edge_weights), .edge_mask(edge_mask),
    .lookup_node(lookup_node), .lookup_next(lookup_next),
    .route_mask(route_mask), .axis_mask(axis_mask),
    .eta_cost(eta_cost), .route_hops(route_hops),
    .ready(ready), .route_valid(route_valid), .busy(busy)
  );
  task check_path;
    input integer expected_eta;
    input integer expected_hops;
    begin
      if (!route_valid || eta_cost !== expected_eta || route_hops !== expected_hops) begin
        $display("FAIL expected eta=%0d hops=%0d got eta=%0d hops=%0d valid=%b",
                 expected_eta, expected_hops, eta_cost, route_hops, route_valid);
        $fatal(1);
      end
      visited=64'd0;
      node=origin;
      for (step=0; step<expected_hops; step=step+1) begin
        if (!route_mask[node] || visited[node]) $fatal(1, "FAIL mask/loop at node %0d", node);
        visited[node]=1'b1;
        lookup_node=node;
        #1;
        r1=node/8; c1=node%8; r2=lookup_next/8; c2=lookup_next%8;
        if (((r1>r2 ? r1-r2 : r2-r1) + (c1>c2 ? c1-c2 : c2-c1)) != 1)
          $fatal(1, "FAIL nonadjacent edge %0d -> %0d", node,lookup_next);
        node=lookup_next;
      end
      if (node != destination || !route_mask[node] || visited[node])
        $fatal(1, "FAIL wrong route destination/loop: %0d",node);
      $display("PASS route %0d->%0d eta=%0d hops=%0d",origin,destination,eta_cost,route_hops);
    end
  endtask
  task run_case;
    begin
      @(negedge clk); start=1;
      @(negedge clk); start=0;
      if (ready !== 0 || route_mask !== 64'd0) $fatal(1,"FAIL invalidation");
      wait (ready == 1);
      #1;
      if (busy) $fatal(1,"FAIL busy stuck");
    end
  endtask
  initial begin
    $dumpfile("route_engine.vcd");
    $dumpvars(0,tb_route_engine);
    repeat (3) @(negedge clk); rst_n=1;
    run_case();
    check_path(14,14);

    origin=0;destination=7;edge_weights[3:0]=0;edge_weights[7:4]=0;
    run_case();check_path(9,9);
    if(edge_mask[0] || edge_mask[1]) $fatal(1,"Closed road used");
    edge_weights[4*56+:4]=15;
    run_case();check_path(23,9);
    edge_weights[4*56+:4]=0;
    run_case();if(route_valid) $fatal(1,"Isolated origin reachable");
    origin=25;destination=25;run_case();check_path(0,0);
    $display("ALL ROUTING TESTS PASSED");
    $finish;
  end
  initial begin
    #300000;
    $fatal(1, "TIMEOUT");
  end
endmodule

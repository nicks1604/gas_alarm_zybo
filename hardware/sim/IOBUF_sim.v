// IOBUF_sim.v
// Modelo de la primitiva IOBUF de Xilinx, SOLO para simular fuera de Vivado
// (Icarus Verilog). En Vivado NO se agrega: Vivado ya trae la primitiva real.
module IOBUF (
    inout  wire IO,
    input  wire I,
    input  wire T,
    output wire O
);
    assign IO = T ? 1'bz : I;
    assign O  = IO;
endmodule

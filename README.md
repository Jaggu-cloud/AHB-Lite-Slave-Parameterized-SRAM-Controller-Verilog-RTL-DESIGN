# AHB-Lite SRAM Slave

Parameterized AHB-Lite slave SRAM controller written in Verilog.

## Features
- AHB-Lite slave interface (HSEL, HADDR, HTRANS, HWRITE, HSIZE, HREADY, etc.)
- Byte, halfword and word accesses with byte-lane enables
- Alignment check, with a two-cycle ERROR response for misaligned or unsupported HSIZE
- Pipelined address/data phase handling
- Write-to-read data forwarding (same-address back-to-back write then read)
- Parameterized memory size (`MEM_BYTES`, power of 2)
- Asynchronous active-low reset (`HRESETn`)

## Parameters
| Parameter   | Default | Description                      |
|-------------|---------|----------------------------------|
| `MEM_BYTES` | 16384   | Memory size in bytes (power of 2) |

## Ports
| Signal      | Dir    | Description                    |
|-------------|--------|--------------------------------|
| `HCLK`      | input  | Clock                          |
| `HRESETn`   | input  | Active-low async reset         |
| `HSEL`      | input  | Slave select                   |
| `HADDR`     | input  | Address                        |
| `HTRANS`    | input  | Transfer type                  |
| `HWRITE`    | input  | Write enable                   |
| `HSIZE`     | input  | Transfer size                  |
| `HBURST`    | input  | Unused                         |
| `HPROT`     | input  | Unused                         |
| `HMASTLOCK` | input  | Unused                         |
| `HREADY`    | input  | Global ready                   |
| `HWDATA`    | input  | Write data                     |
| `HRDATA`    | output | Read data                      |
| `HREADYOUT` | output | Slave ready                    |
| `HRESP`     | output | Response (OKAY/ERROR)          |

## RTL

```verilog
module ahb_sram #(
  parameter MEM_BYTES = 16384                 // memory size in bytes (power of 2)
)(
  // Global signals
  input  wire        HCLK,
  input  wire        HRESETn,

  // Slave select (from address decoder)
  input  wire        HSEL,

  // Address and control (address phase)
  input  wire [31:0] HADDR,
  input  wire [1:0]  HTRANS,
  input  wire        HWRITE,
  input  wire [2:0]  HSIZE,
  input  wire [2:0]  HBURST,                  // not needed: address given per beat
  input  wire [3:0]  HPROT,                   // not needed: no protection checks
  input  wire        HMASTLOCK,               // not needed: interconnect keeps lock
  input  wire        HREADY,                  // global ready (from slave mux)

  // Data (data phase)
  input  wire [31:0] HWDATA,
  output wire [31:0] HRDATA,

  // Transfer response
  output wire        HREADYOUT,
  output wire        HRESP
);

  //---------------------------------------------------------------------------
  // Local parameters
  //---------------------------------------------------------------------------
  localparam AW    = $clog2(MEM_BYTES);       // byte address width
  localparam DEPTH = MEM_BYTES / 4;           // number of 32-bit words

  // HTRANS encoding
  localparam TRANS_IDLE   = 2'b00;
  localparam TRANS_BUSY   = 2'b01;
  localparam TRANS_NONSEQ = 2'b10;
  localparam TRANS_SEQ    = 2'b11;

  // HSIZE encoding
  localparam SIZE_BYTE = 3'b000;
  localparam SIZE_HALF = 3'b001;
  localparam SIZE_WORD = 3'b010;

  // HRESP encoding
  localparam RESP_OKAY  = 1'b0;
  localparam RESP_ERROR = 1'b1;

  // Response FSM states
  localparam ST_OKAY = 2'd0;                  // normal, HREADYOUT = 1
  localparam ST_ERR1 = 2'd1;                  // error cycle 1, HREADYOUT = 0
  localparam ST_ERR2 = 2'd2;                  // error cycle 2, HREADYOUT = 1

  //---------------------------------------------------------------------------
  // Address phase decode
  //---------------------------------------------------------------------------
  // A transfer is accepted only when this slave is selected, the previous
  // transfer on the bus has completed (HREADY) and it is NONSEQ or SEQ.
  wire trans_valid = HSEL & HREADY & HTRANS[1];

  // Byte-lane enables and alignment check
  reg [3:0] byte_en;
  reg       size_err;

  always @(*) begin
    byte_en  = 4'b0000;
    size_err = 1'b0;
    case (HSIZE)
      SIZE_BYTE: byte_en = 4'b0001 << HADDR[1:0];
      SIZE_HALF: begin
        byte_en  = HADDR[1] ? 4'b1100 : 4'b0011;
        size_err = HADDR[0];                  // halfword must be 2-byte aligned
      end
      SIZE_WORD: begin
        byte_en  = 4'b1111;
        size_err = |HADDR[1:0];               // word must be 4-byte aligned
      end
      default:   size_err = 1'b1;             // wider than the 32-bit bus
    endcase
  end

  wire acc_ok   = trans_valid & ~size_err;    // legal access
  wire acc_err  = trans_valid &  size_err;    // illegal access -> ERROR
  wire rd_start = acc_ok & ~HWRITE;

  //---------------------------------------------------------------------------
  // Response FSM (OKAY / two-cycle ERROR)
  //---------------------------------------------------------------------------
  reg [1:0] resp_state;

  always @(posedge HCLK or negedge HRESETn) begin
    if (!HRESETn)
      resp_state <= ST_OKAY;
    else begin
      case (resp_state)
        ST_OKAY: if (acc_err) resp_state <= ST_ERR1;
        ST_ERR1:              resp_state <= ST_ERR2;
        ST_ERR2:              resp_state <= acc_err ? ST_ERR1 : ST_OKAY;
        default:              resp_state <= ST_OKAY;
      endcase
    end
  end

  assign HREADYOUT = (resp_state != ST_ERR1);
  assign HRESP     = (resp_state == ST_OKAY) ? RESP_OKAY : RESP_ERROR;

  //---------------------------------------------------------------------------
  // Data phase registers (address phase info held for the data phase)
  //---------------------------------------------------------------------------
  reg          dp_write;                      // data phase of a valid write
  reg [AW-1:2] dp_addr;                       // word address
  reg [3:0]    dp_be;                         // byte-lane enables

  always @(posedge HCLK or negedge HRESETn) begin
    if (!HRESETn) begin
      dp_write <= 1'b0;
      dp_addr  <= {(AW-2){1'b0}};
      dp_be    <= 4'b0000;
    end else begin
      dp_write <= acc_ok & HWRITE;
      if (acc_ok) begin
        dp_addr <= HADDR[AW-1:2];
        dp_be   <= byte_en;
      end
    end
  end

  //---------------------------------------------------------------------------
  // Memory array
  //---------------------------------------------------------------------------
  reg [31:0] mem [0:DEPTH-1];

  // Write: HWDATA is valid in the data phase
  always @(posedge HCLK) begin
    if (dp_write) begin
      if (dp_be[0]) mem[dp_addr][ 7: 0] <= HWDATA[ 7: 0];
      if (dp_be[1]) mem[dp_addr][15: 8] <= HWDATA[15: 8];
      if (dp_be[2]) mem[dp_addr][23:16] <= HWDATA[23:16];
      if (dp_be[3]) mem[dp_addr][31:24] <= HWDATA[31:24];
    end
  end

  wire [AW-1:2] rd_addr = HADDR[AW-1:2];
  wire          fwd     = dp_write & (dp_addr == rd_addr);
  reg  [31:0]   rdata;

  always @(posedge HCLK) begin
    if (rd_start) begin
      rdata[ 7: 0] <= (fwd & dp_be[0]) ? HWDATA[ 7: 0] : mem[rd_addr][ 7: 0];
      rdata[15: 8] <= (fwd & dp_be[1]) ? HWDATA[15: 8] : mem[rd_addr][15: 8];
      rdata[23:16] <= (fwd & dp_be[2]) ? HWDATA[23:16] : mem[rd_addr][23:16];
      rdata[31:24] <= (fwd & dp_be[3]) ? HWDATA[31:24] : mem[rd_addr][31:24];
    end
  end

  assign HRDATA = rdata;

endmodule
```

## Status
RTL design complete. Testbench and verification: in progress.

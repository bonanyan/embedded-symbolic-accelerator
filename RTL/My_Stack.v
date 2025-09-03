`timescale 10ps/1ps

module My_Stack #(
	parameter	WRITE_GUARD =   "ON" ,	// 模式配置：“ON”开启栈顶写保护； “OFF”关闭写保护
	parameter	DATA_WIDTH	=	32   ,	// 数据位宽
	parameter	STACK_WIDTH =	8 	  	// log2(堆栈大小)
)
(
	input							sclk	,	// 同步时钟
	input							rst_n	,	// 低复位

	input							wr_en	,	// 写使能
	input		[DATA_WIDTH-1:0]	din		,	// 写数据
	output reg						full	,	// 写满标志

	input							rd_en	,	// 读使能
	output reg	[DATA_WIDTH-1:0]	dout	,	// 读数据
	output   						empty 		// 读空标志
);

    localparam	STACK_DEPTH = 	2**STACK_WIDTH;

    reg		[DATA_WIDTH-1:0]	syc_ram	[STACK_DEPTH-1:0];	// RAM
    reg		[STACK_WIDTH:0]	sp;								// SP指针
    wire	[STACK_WIDTH:0]	index = $signed(sp) + 1;		 // ram元素索引


    // RAM读写控制
    generate
        if( WRITE_GUARD == "ON" ) begin: gen_protect // 堆栈写满保护模式
            reg	guard_flag;	// 栈顶写满保护标志
            always @(posedge sclk or negedge rst_n) begin : wr_rd
                integer i;
                if ( rst_n == 1'b0 ) begin
                    for( i = 0; i < STACK_DEPTH; i = i+1 )
                        syc_ram[i] <= 640'd0;
                    dout <= 640'd0;
                    guard_flag <= 1'b0;
                end else begin
                    if( wr_en & rd_en ) begin
                        dout <= din;
                        guard_flag <= 1'b0;
                    end else if( wr_en && (index < STACK_DEPTH) ) begin
                        if( index < (STACK_DEPTH - 1) ) begin
                            syc_ram[index] <= din;
                        end else begin
                            if( guard_flag == 1'b0 ) begin
                                syc_ram[index] <= din;
                                guard_flag <= 1'b1;
                            end
                        end
                    end else if( rd_en ) begin
                        dout <= syc_ram[sp];
                        guard_flag <= 1'b0;
                    end
                end
            end
        end else begin: gen_no_protect  // 无写满保护模式
            always @(posedge sclk or negedge rst_n) begin : wr_rd
                integer i;
                if ( rst_n == 1'b0 ) begin
                    for( i = 0; i < STACK_DEPTH; i = i+1 )
                        syc_ram[i] <= 640'd0;
                    dout <= 640'd0;
                end else begin
                    if( wr_en & rd_en ) begin
                        dout <= din;
                    end else if( wr_en && (index < STACK_DEPTH) ) begin
                        syc_ram[index] <= din;
                    end else if( rd_en ) begin
                        dout <= syc_ram[index];
                    end
                end
            end
        end
    endgenerate

    // SP指针控制
    always @(posedge sclk or negedge rst_n) begin
        if ( rst_n == 1'b0 ) begin
            sp <= -1;
        end else begin
            if( wr_en & rd_en ) begin
                sp <= sp;
            end else if( wr_en && (index < STACK_DEPTH - 1) ) begin
                sp <= sp + 1'b1;
            end else if( rd_en && (index > 640'd0) ) begin
                sp <= sp - 1'b1;
            end else begin
                sp <= sp;
            end
        end
    end

    // 栈满判断状态机
    reg	full_state;
    always @(posedge sclk or negedge rst_n) begin
        if ( rst_n == 1'b0 ) begin
            full_state <= 1'b0;
            full  <= 1'b0;
        end else begin
            case( full_state )
                // 未满状态
                1'b0 : begin
                    if( wr_en && (index == STACK_DEPTH - 1) ) begin
                        full  <= 1'b1;
                        full_state <= 1'b1;
                    end else begin
                        full  <= 1'b0;
                        full_state <= 1'b0;
                    end
                end

                // 栈满状态
                1'b1 : begin
                    if( rd_en ) begin
                        full  <= 1'b0;
                        full_state <= 1'b0;
                    end else begin
                        full  <= 1'b1;
                        full_state <= 1'b1;
                    end
                end
            endcase
        end
    end

    assign empty = (~|index);
    // // 栈空判断状态机
    // reg empty_state;
    // always @(posedge sclk or negedge rst_n) begin
    //     if ( rst_n == 1'b0 ) begin
    //         empty_state <= 1'b1;
    //         empty <= 1'b1;
    //     end else begin
    //         case( empty_state )
    //             // 未空状态
    //             1'b0 : begin
    //                 if( rd_en && (index == 'd0) ) begin
    //                     empty  <= 1'b1;
    //                     empty_state <= 1'b1;
    //                 end else begin
    //                     empty  <= 1'b0;
    //                     empty_state <= 1'b0;
    //                 end
    //             end

    //             // 栈空状态
    //             1'b1 : begin
    //                 if( wr_en ) begin
    //                     empty  <= 1'b0;
    //                     empty_state <= 1'b0;
    //                 end else begin
    //                     empty  <= 1'b1;
    //                     empty_state <= 1'b1;
    //                 end
    //             end
    //         endcase
    //     end
    // end

endmodule

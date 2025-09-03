// Constant
    `ifndef ONE // 1
    `define ONE(WL) {{(WL-1){1'b0}}, 1'b1}
    `endif

    `ifndef ZERO // 0
    `define ZERO(WL) {(WL){1'b0}}
    `endif

    `ifndef ALL1 // 111111
    `define ALL1(WL) {(WL){1'b1}}
    `endif

// Working Memory
    `ifndef WME_ADDR_WIDTH // 存储WME的RAM的地址线位宽
    `define WME_ADDR_WIDTH 10
    // `define WME_ADDR_WIDTH 5
    `endif

    `ifndef WMU_WL // WME中identifier、attribute、value (working-memory unit，WMU) 的字长（word length，WL）
    `define WMU_WL (`WMU_FLAG_WL + `WMU_CODE_WL)
    `endif

        `ifndef WMU_FLAG_WL // WMU中flag标志位（表示WMU属于identifier还是attribute还是constant还是operator）字长
        `define WMU_FLAG_WL 3
        `endif

        `ifndef WMU_CODE_WL // WMU中编码部分（表示WMU的内容）字长
        `define WMU_CODE_WL 13
        `endif

// Rule
    `ifndef LOG2_MAX_RULE_NUM // log2(一个程序中rule的总个数)
    `define LOG2_MAX_RULE_NUM 5
    `endif

    `ifndef EXTEND_COND_ID_WL // 附加条件标志位字长
    `define EXTEND_COND_ID_WL 3
    `endif

    `ifndef MATH_FLAG_WL    // 如果action的value是两个操作数运算的结果，表示运算是什么的那几位的位数
    `define MATH_FLAG_WL 3
    `endif

// Operator
    `ifndef OPR_NUM_WL // operator编号的字长
    `define OPR_NUM_WL (`WMU_CODE_WL-1)
    `endif

// // Impasse
//     `ifndef MAX_ITEM_NUM // 最多允许的impasse中item的个数
//     `define MAX_ITEM_NUM 5
//     `endif

//     `ifndef MAX_SUBSTA_NUM // 最多允许的substate的个数
//     `define MAX_SUBSTA_NUM 8
//     `endif

//     `ifndef LOG2_MAX_SUBSTA_NUM // log2(最多允许的substate的个数)
//     `define LOG2_MAX_SUBSTA_NUM 3
//     `endif

// Data
    // WMU_FLAG
        // `ifndef WMU_FLAG_IDE // 表示此WMU是identifier
        // `define WMU_FLAG_IDE `WMU_FLAG_WL'd1
        // `endif

        `ifndef WMU_FLAG_ATT // 表示此WMU是attribute
        `define WMU_FLAG_ATT `WMU_FLAG_WL'd2
        `endif

        `ifndef WMU_FLAG_CONST // 表示此WMU是constant
        `define WMU_FLAG_CONST `WMU_FLAG_WL'd3
        `endif

        `ifndef WMU_FLAG_OPR // 表示此WMU是operator
        `define WMU_FLAG_OPR `WMU_FLAG_WL'd4
        `endif

        `ifndef WMU_FLAG_STA // 表示此WMU是state
        `define WMU_FLAG_STA `WMU_FLAG_WL'd5
        `endif

        `ifndef WMU_FLAG_VAR // 表示此WMU是由只存在于action中的variable产生的
        `define WMU_FLAG_VAR `WMU_FLAG_WL'd6
        `endif

    // WMU_CODE
        // Identifier
            `ifndef WMU_CODE_IDE_D1 // 表示此WMU是identifier D1
            `define WMU_CODE_IDE_D1 `WMU_CODE_WL'd0
            `endif

        // Attribute
            `ifndef WMU_CODE_ATT_OPR // 表示此WMU是attribute operator
            `define WMU_CODE_ATT_OPR `WMU_CODE_WL'd0
            `endif

            `ifndef WMU_CODE_ATT_SUP // 表示此WMU是attribute superstate
            `define WMU_CODE_ATT_SUP `WMU_CODE_WL'd1
            `endif

            `ifndef WMU_CODE_ATT_TOP // 表示此WMU是attribute top-state
            `define WMU_CODE_ATT_TOP `WMU_CODE_WL'd2
            `endif

            `ifndef WMU_CODE_ATT_DSR // 表示此WMU是attribute desired
            `define WMU_CODE_ATT_DSR `WMU_CODE_WL'd3
            `endif

            `ifndef WMU_CODE_ATT_NAME // 表示此WMU是attribute name
            `define WMU_CODE_ATT_NAME `WMU_CODE_WL'd4
            `endif

            `ifndef WMU_CODE_ATT_ATT // 表示此WMU是attribute 表示此WMU是attribute
            `define WMU_CODE_ATT_ATT `WMU_CODE_WL'd5
            `endif

            `ifndef WMU_CODE_ATT_IMP // 表示此WMU是attribute impasse
            `define WMU_CODE_ATT_IMP `WMU_CODE_WL'd6
            `endif

            `ifndef WMU_CODE_ATT_ITEM // 表示此WMU是attribute item
            `define WMU_CODE_ATT_ITEM `WMU_CODE_WL'd7
            `endif

        // Constant
            // Constant Flag
                `ifndef WMU_CODE_CONST_FLAG_ENU // 表示此WMU是enumerate类型的constant
                `define WMU_CODE_CONST_FLAG_ENU 2'd0
                `endif

                `ifndef WMU_CODE_CONST_FLAG_INT // 表示此WMU是integer类型的constant
                `define WMU_CODE_CONST_FLAG_INT 2'd1
                `endif

                `ifndef WMU_CODE_CONST_FLAG_FLT // 表示此WMU是float类型的constant
                `define WMU_CODE_CONST_FLAG_FLT 2'd2
                `endif

                `ifndef WMU_CODE_CONST_FLAG_STR // 表示此WMU是string类型的constant
                `define WMU_CODE_CONST_FLAG_STR 2'd3
                `endif

            // Constant Content
                // Enumeration
                    `ifndef WMU_CODE_CONST_ENU_NIL // 表示此WMU是enumerate类型的constant：nil
                    `define WMU_CODE_CONST_ENU_NIL 11'd0
                    `endif

                    `ifndef WMU_CODE_CONST_ENU_CFT // 表示此WMU是enumerate类型的constant：conflict
                    `define WMU_CODE_CONST_ENU_CFT 11'd1
                    `endif

                    `ifndef WMU_CODE_CONST_ENU_TIE // 表示此WMU是enumerate类型的constant：tie
                    `define WMU_CODE_CONST_ENU_TIE 11'd2
                    `endif

                    `ifndef WMU_CODE_CONST_ENU_NOC // 表示此WMU是enumerate类型的constant：no-change
                    `define WMU_CODE_CONST_ENU_NOC 11'd3
                    `endif

                    `ifndef WMU_CODE_CONST_ENU_OPR // 表示此WMU是enumerate类型的constant：operator
                    `define WMU_CODE_CONST_ENU_OPR 11'd4
                    `endif

                    `ifndef WMU_CODE_CONST_ENU_STA // 表示此WMU是enumerate类型的constant：state
                    `define WMU_CODE_CONST_ENU_STA 11'd5
                    `endif

                // Integer
                // Float
                // String
        
        // Operator
            `ifndef OPR_SEL // 表示此operator被选中
            `define OPR_SEL 1'b1
            `endif

            `ifndef OPR_UNSEL // 表示此operator未被选中
            `define OPR_UNSEL 1'b0
            `endif
        
        // State
            `ifndef WMU_CODE_STA_S1 // 表示此WMU是identifier S1
            `define WMU_CODE_STA_S1 `WMU_CODE_WL'd1
            `endif

            `ifndef WMU_CODE_STA_S2 // 表示此WMU是identifier S2
            `define WMU_CODE_STA_S2 `WMU_CODE_WL'd2
            `endif

            `ifndef WMU_CODE_STA_S3 // 表示此WMU是identifier S3
            `define WMU_CODE_STA_S3 `WMU_CODE_WL'd3
            `endif

            `ifndef WMU_CODE_STA_S4 // 表示此WMU是identifier S4
            `define WMU_CODE_STA_S4 `WMU_CODE_WL'd4
            `endif

    // Condition
        `ifndef EXTEND_COND_ID_NON // 附加条件：WME不存在
        `define EXTEND_COND_ID_NON `EXTEND_COND_ID_WL'd1
        `endif

        `ifndef EXTEND_COND_ID_GT // 附加条件：大于
        `define EXTEND_COND_ID_GT `EXTEND_COND_ID_WL'd2
        `endif

        `ifndef EXTEND_COND_ID_LT // 附加条件：小于
        `define EXTEND_COND_ID_LT `EXTEND_COND_ID_WL'd3
        `endif

        `ifndef EXTEND_COND_ID_GE // 附加条件：大于等于
        `define EXTEND_COND_ID_GE `EXTEND_COND_ID_WL'd4
        `endif

        `ifndef EXTEND_COND_ID_LE // 附加条件：小于等于
        `define EXTEND_COND_ID_LE `EXTEND_COND_ID_WL'd5
        `endif

        `ifndef EXTEND_COND_ID_NE // 附加条件：不相同
        `define EXTEND_COND_ID_NE `EXTEND_COND_ID_WL'd6
        `endif

    // Action
        `ifndef MATH_FLAG_NOP // 如果action的value不含数学运算
        `define MATH_FLAG_NOP `MATH_FLAG_WL'd0
        `endif

        `ifndef MATH_FLAG_PLUS // 如果action的value是两个操作数相加的结果
        `define MATH_FLAG_PLUS `MATH_FLAG_WL'd1
        `endif

        `ifndef MATH_FLAG_MINUS // 如果action的value是两个操作数相减的结果
        `define MATH_FLAG_MINUS `MATH_FLAG_WL'd2
        `endif

        `ifndef MATH_FLAG_MULTIPLE // 如果action的value是两个操作数相乘的结果
        `define MATH_FLAG_MULTIPLE `MATH_FLAG_WL'd3
        `endif

        `ifndef MATH_FLAG_DIVIDE // 如果action的value是两个操作数相除的结果
        `define MATH_FLAG_DIVIDE `MATH_FLAG_WL'd4
        `endif

    // Impasse
        `ifndef IMP_STA_NO // Impasse type: State no-change
        `define IMP_STA_NO 2'd0
        `endif

        `ifndef IMP_OPR_TIE // Impasse type: Operator tie
        `define IMP_OPR_TIE 2'd1
        `endif

        `ifndef IMP_OPR_CFT // Impasse type: Operator conflict
        `define IMP_OPR_CFT 2'd2
        `endif

        `ifndef IMP_OPR_NO // Impasse type: Operator no-change
        `define IMP_OPR_NO 2'd3
        `endif
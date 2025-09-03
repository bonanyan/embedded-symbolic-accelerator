// water-jug
    // identifier (begin from 1)
        `ifndef WMU_CODE_IDE_J1 // 表示此WMU是identifier J1
        `define WMU_CODE_IDE_J1 `WMU_CODE_WL'd1
        `endif

        `ifndef WMU_CODE_IDE_J2 // 表示此WMU是identifier J2
        `define WMU_CODE_IDE_J2 `WMU_CODE_WL'd2
        `endif

        `ifndef WMU_CODE_IDE_K1 // 表示此WMU是identifier K1
        `define WMU_CODE_IDE_K1 `WMU_CODE_WL'd3
        `endif

    // attribute (begin from 8)
        `ifndef WMU_CODE_ATT_JUG // 表示此WMU是attribute jug
        `define WMU_CODE_ATT_JUG `WMU_CODE_WL'd8
        `endif

        `ifndef WMU_CODE_ATT_VOL // 表示此WMU是attribute volume
        `define WMU_CODE_ATT_VOL `WMU_CODE_WL'd9
        `endif

        `ifndef WMU_CODE_ATT_CON // 表示此WMU是attribute contents
        `define WMU_CODE_ATT_CON `WMU_CODE_WL'd10
        `endif

        `ifndef WMU_CODE_ATT_EMP // 表示此WMU是attribute empty
        `define WMU_CODE_ATT_EMP `WMU_CODE_WL'd11
        `endif

        `ifndef WMU_CODE_ATT_FILL_JUG // 表示此WMU是attribute fill-jug
        `define WMU_CODE_ATT_FILL_JUG `WMU_CODE_WL'd12
        `endif

        `ifndef WMU_CODE_ATT_EMP_JUG // 表示此WMU是attribute empty-jug
        `define WMU_CODE_ATT_EMP_JUG `WMU_CODE_WL'd13
        `endif

    // constant (begin from 6)
        `ifndef WMU_CODE_CONST_ENU_INIT // 表示此WMU是enumerate类型的constant：initialize-water-jug
        `define WMU_CODE_CONST_ENU_INIT 11'd6
        `endif

        `ifndef WMU_CODE_CONST_ENU_JUG // 表示此WMU是enumerate类型的constant：water-jug
        `define WMU_CODE_CONST_ENU_JUG 11'd7
        `endif

        `ifndef WMU_CODE_CONST_ENU_FILL // 表示此WMU是enumerate类型的constant：fill
        `define WMU_CODE_CONST_ENU_FILL 11'd8
        `endif

        `ifndef WMU_CODE_CONST_ENU_EMP // 表示此WMU是enumerate类型的constant：empty
        `define WMU_CODE_CONST_ENU_EMP 11'd9
        `endif

        `ifndef WMU_CODE_CONST_ENU_POU // 表示此WMU是enumerate类型的constant：pour
        `define WMU_CODE_CONST_ENU_POU 11'd10
        `endif

// blocks-world
    // identifier (begin from 1)
        `ifndef WMU_CODE_IDE_TAB // 表示此WMU是identifier table
        `define WMU_CODE_IDE_TAB `WMU_CODE_WL'd1
        `endif

        `ifndef WMU_CODE_IDE_OT1 // 表示此WMU是identifier ontop1
        `define WMU_CODE_IDE_OT1 `WMU_CODE_WL'd2
        `endif

        `ifndef WMU_CODE_IDE_OT2 // 表示此WMU是identifier ontop2
        `define WMU_CODE_IDE_OT2 `WMU_CODE_WL'd3
        `endif

        `ifndef WMU_CODE_IDE_OT3 // 表示此WMU是identifier ontop3
        `define WMU_CODE_IDE_OT3 `WMU_CODE_WL'd4
        `endif

        `ifndef WMU_CODE_IDE_OT4 // 表示此WMU是identifier ontop4
        `define WMU_CODE_IDE_OT4 `WMU_CODE_WL'd5
        `endif

        `ifndef WMU_CODE_IDE_OT5 // 表示此WMU是identifier ontop5
        `define WMU_CODE_IDE_OT5 `WMU_CODE_WL'd6
        `endif

        `ifndef WMU_CODE_IDE_DOT1 // 表示此WMU是identifier dontop1
        `define WMU_CODE_IDE_DOT1 `WMU_CODE_WL'd7
        `endif

        `ifndef WMU_CODE_IDE_DOT2 // 表示此WMU是identifier dontop2
        `define WMU_CODE_IDE_DOT2 `WMU_CODE_WL'd8
        `endif


        `ifndef WMU_CODE_IDE_DOT3 // 表示此WMU是identifier dontop3
        `define WMU_CODE_IDE_DOT3 `WMU_CODE_WL'd9
        `endif

        `ifndef WMU_CODE_IDE_DOT4 // 表示此WMU是identifier dontop4
        `define WMU_CODE_IDE_DOT4 `WMU_CODE_WL'd10
        `endif

        `ifndef WMU_CODE_IDE_DOT5 // 表示此WMU是identifier dontop5
        `define WMU_CODE_IDE_DOT5 `WMU_CODE_WL'd11
        `endif

        `ifndef WMU_CODE_IDE_BLKA // 表示此WMU是identifier blockA
        `define WMU_CODE_IDE_BLKA `WMU_CODE_WL'd12
        `endif

        `ifndef WMU_CODE_IDE_BLKB // 表示此WMU是identifier blockB
        `define WMU_CODE_IDE_BLKB `WMU_CODE_WL'd13
        `endif

        `ifndef WMU_CODE_IDE_BLKC // 表示此WMU是identifier blockC
        `define WMU_CODE_IDE_BLKC `WMU_CODE_WL'd14
        `endif

        `ifndef WMU_CODE_IDE_BLKD // 表示此WMU是identifier blockD
        `define WMU_CODE_IDE_BLKD `WMU_CODE_WL'd15
        `endif

        `ifndef WMU_CODE_IDE_BLKE // 表示此WMU是identifier blockE
        `define WMU_CODE_IDE_BLKE `WMU_CODE_WL'd16
        `endif

    // attribute (begin from 8)
        `ifndef WMU_CODE_ATT_OBJ // 表示此WMU是attribute object
        `define WMU_CODE_ATT_OBJ `WMU_CODE_WL'd8
        `endif

        `ifndef WMU_CODE_ATT_OT // 表示此WMU是attribute ontop
        `define WMU_CODE_ATT_OT `WMU_CODE_WL'd9
        `endif

        `ifndef WMU_CODE_ATT_BOT_BLK // 表示此WMU是attribute bottom-block
        `define WMU_CODE_ATT_BOT_BLK `WMU_CODE_WL'd10
        `endif

        `ifndef WMU_CODE_ATT_CLR // 表示此WMU是attribute clear
        `define WMU_CODE_ATT_CLR `WMU_CODE_WL'd11
        `endif

        `ifndef WMU_CODE_ATT_TYP // 表示此WMU是attribute type
        `define WMU_CODE_ATT_TYP `WMU_CODE_WL'd12
        `endif

        `ifndef WMU_CODE_ATT_INP_OBJ // 表示此WMU是attribute inplace-object
        `define WMU_CODE_ATT_INP_OBJ `WMU_CODE_WL'd13
        `endif

        `ifndef WMU_CODE_ATT_TOP_BLK // 表示此WMU是attribute top-block
        `define WMU_CODE_ATT_TOP_BLK `WMU_CODE_WL'd14
        `endif

        `ifndef WMU_CODE_ATT_MOV_BLK // 表示此WMU是attribute moving-block
        `define WMU_CODE_ATT_MOV_BLK `WMU_CODE_WL'd15
        `endif

        `ifndef WMU_CODE_ATT_DST // 表示此WMU是attribute destination
        `define WMU_CODE_ATT_DST `WMU_CODE_WL'd16
        `endif

    // constant (begin from 6)
        `ifndef WMU_CODE_CONST_ENU_INIT // 表示此WMU是enumerate类型的constant：initialize-blocks-world
        `define WMU_CODE_CONST_ENU_INIT 11'd6
        `endif

        `ifndef WMU_CODE_CONST_ENU_BLK_WRD // 表示此WMU是enumerate类型的constant：blocks-world
        `define WMU_CODE_CONST_ENU_BLK_WRD 11'd7
        `endif

        `ifndef WMU_CODE_CONST_ENU_TAB // 表示此WMU是enumerate类型的constant：table
        `define WMU_CODE_CONST_ENU_TAB 11'd8
        `endif

        `ifndef WMU_CODE_CONST_ENU_BLK // 表示此WMU是enumerate类型的constant：block
        `define WMU_CODE_CONST_ENU_BLK 11'd9
        `endif

        `ifndef WMU_CODE_CONST_ENU_MOV_BLK // 表示此WMU是enumerate类型的constant：move-block
        `define WMU_CODE_CONST_ENU_MOV_BLK 11'd10
        `endif

        `ifndef WMU_CODE_CONST_ENU_NO // 表示此WMU是enumerate类型的constant：no
        `define WMU_CODE_CONST_ENU_NO 11'd11
        `endif

// car-ctrl
    // identifier (begin from 1)

    // attribute (begin from 8)
        `ifndef WMU_CODE_ATT_CAR // 表示此WMU是attribute car
        `define WMU_CODE_ATT_CAR `WMU_CODE_WL'd8
        `endif

        `ifndef WMU_CODE_ATT_ROAD // 表示此WMU是attribute road
        `define WMU_CODE_ATT_ROAD `WMU_CODE_WL'd9
        `endif

        `ifndef WMU_CODE_ATT_DIR // 表示此WMU是attribute direction
        `define WMU_CODE_ATT_DIR `WMU_CODE_WL'd10
        `endif

        `ifndef WMU_CODE_ATT_LEFT // 表示此WMU是attribute left
        `define WMU_CODE_ATT_LEFT `WMU_CODE_WL'd11
        `endif

        `ifndef WMU_CODE_ATT_MID // 表示此WMU是attribute mid
        `define WMU_CODE_ATT_MID `WMU_CODE_WL'd12
        `endif

        `ifndef WMU_CODE_ATT_RIGHT // 表示此WMU是attribute right
        `define WMU_CODE_ATT_RIGHT `WMU_CODE_WL'd13
        `endif

        `ifndef WMU_CODE_ATT_NL // 表示此WMU是attribute near-left
        `define WMU_CODE_ATT_NL `WMU_CODE_WL'd14
        `endif

        `ifndef WMU_CODE_ATT_NM // 表示此WMU是attribute near-mid
        `define WMU_CODE_ATT_NM `WMU_CODE_WL'd15
        `endif

        `ifndef WMU_CODE_ATT_NR // 表示此WMU是attribute near-right
        `define WMU_CODE_ATT_NR `WMU_CODE_WL'd16
        `endif

        `ifndef WMU_CODE_ATT_STR // 表示此WMU是attribute steer
        `define WMU_CODE_ATT_STR `WMU_CODE_WL'd17
        `endif

    // constant (begin from 6)
        `ifndef WMU_CODE_CONST_ENU_INIT // 表示此WMU是enumerate类型的constant: initialize-car-ctrl
        `define WMU_CODE_CONST_ENU_INIT 11'd6
        `endif

        `ifndef WMU_CODE_CONST_ENU_CAR // 表示此WMU是enumerate类型的constant: car-ctrl
        `define WMU_CODE_CONST_ENU_CAR 11'd7
        `endif

        `ifndef WMU_CODE_CONST_ENU_TLO // 表示此WMU是enumerate类型的constant: turn-left-obstacle
        `define WMU_CODE_CONST_ENU_TLO 11'd8
        `endif

        `ifndef WMU_CODE_CONST_ENU_LEFT // 表示此WMU是enumerate类型的constant: left
        `define WMU_CODE_CONST_ENU_LEFT 11'd9
        `endif

        `ifndef WMU_CODE_CONST_ENU_TLR // 表示此WMU是enumerate类型的constant: turn-left-road
        `define WMU_CODE_CONST_ENU_TLR 11'd10
        `endif

        `ifndef WMU_CODE_CONST_ENU_TRO // 表示此WMU是enumerate类型的constant: turn-right-obstacle
        `define WMU_CODE_CONST_ENU_TRO 11'd11
        `endif

        `ifndef WMU_CODE_CONST_ENU_RIGHT // 表示此WMU是enumerate类型的constant: right
        `define WMU_CODE_CONST_ENU_RIGHT 11'd12
        `endif

        `ifndef WMU_CODE_CONST_ENU_TRR // 表示此WMU是enumerate类型的constant: turn-right-road
        `define WMU_CODE_CONST_ENU_TRR 11'd13
        `endif

        `ifndef WMU_CODE_CONST_ENU_FWD // 表示此WMU是enumerate类型的constant: forward
        `define WMU_CODE_CONST_ENU_FWD 11'd14
        `endif

        `ifndef WMU_CODE_CONST_ENU_MID // 表示此WMU是enumerate类型的constant: mid
        `define WMU_CODE_CONST_ENU_MID 11'd15
        `endif

        `ifndef WMU_CODE_CONST_ENU_BLKED // 表示此WMU是enumerate类型的constant: blocked
        `define WMU_CODE_CONST_ENU_BLKED 11'd16
        `endif

        `ifndef WMU_CODE_CONST_ENU_CLR // 表示此WMU是enumerate类型的constant: clear
        `define WMU_CODE_CONST_ENU_CLR 11'd17
        `endif

// loop
    // identifier (begin from 1)

    // attribute (begin from 8)
        `ifndef WMU_CODE_ATT_CNT // 表示此WMU是attribute cnt
        `define WMU_CODE_ATT_CNT `WMU_CODE_WL'd8
        `endif

    // constant (begin from 6)
        `ifndef WMU_CODE_CONST_ENU_INIT // 表示此WMU是enumerate类型的constant：initialize-loop
        `define WMU_CODE_CONST_ENU_INIT 11'd6
        `endif

        `ifndef WMU_CODE_CONST_ENU_LOOP // 表示此WMU是enumerate类型的constant：loop
        `define WMU_CODE_CONST_ENU_LOOP 11'd7
        `endif

        `ifndef WMU_CODE_CONST_ENU_INC // 表示此WMU是enumerate类型的constant：inc
        `define WMU_CODE_CONST_ENU_INC 11'd8
        `endif

// substa-test
    // identifier (begin from 2)
        `ifndef WMU_CODE_IDE_W1 // 表示此WMU是identifier w1
        `define WMU_CODE_IDE_W1 `WMU_CODE_WL'd1
        `endif

        `ifndef WMU_CODE_IDE_W2 // 表示此WMU是identifier w2
        `define WMU_CODE_IDE_W2 `WMU_CODE_WL'd2
        `endif

        `ifndef WMU_CODE_IDE_W3 // 表示此WMU是identifier w3
        `define WMU_CODE_IDE_W3 `WMU_CODE_WL'd3
        `endif

        `ifndef WMU_CODE_IDE_W4 // 表示此WMU是identifier w4
        `define WMU_CODE_IDE_W4 `WMU_CODE_WL'd4
        `endif

    // attribute (begin from 8)
        `ifndef WMU_CODE_ATT_ATT1 // 表示此WMU是attribute att1
        `define WMU_CODE_ATT_ATT1 `WMU_CODE_WL'd8
        `endif

        `ifndef WMU_CODE_ATT_ATT2 // 表示此WMU是attribute att2
        `define WMU_CODE_ATT_ATT2 `WMU_CODE_WL'd9
        `endif

        `ifndef WMU_CODE_ATT_ATT3 // 表示此WMU是attribute att3
        `define WMU_CODE_ATT_ATT3 `WMU_CODE_WL'd10
        `endif

        `ifndef WMU_CODE_ATT_ATT4 // 表示此WMU是attribute att4
        `define WMU_CODE_ATT_ATT4 `WMU_CODE_WL'd11
        `endif

    // constant (begin from 6)
        `ifndef WMU_CODE_CONST_ENU_S2O1 // 表示此WMU是enumerate类型的constant S2*O1
        `define WMU_CODE_CONST_ENU_S2O1 11'd6
        `endif

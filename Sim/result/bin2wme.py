import os
os.chdir(os.path.dirname(__file__))

g_wmu_wl = 16
g_cntt_wl = 13   # cntt = content
g_cst_cntt_wl = 11
g_opr_num_wl = 12
g_rule_num_wl = 5
g_type_mask = 0b1110000000000000
g_cntt_mask = ~g_type_mask
g_cst_type_mask = 0b1100000000000
g_cst_cntt_mask = ~g_cst_type_mask
# g_opr_sel_mask = 0b1000000000000
# g_opr_num_mask = ~g_opr_sel_mask

g_type_ide = 1
g_type_att = 2
g_type_cst = 3
g_type_opr = 4
g_type_sta = 5
g_type_var = 6
g_cst_enu = 0
g_cst_int = 1
g_cst_flt = 2
g_cst_str = 3
g_ide_lut_init = ['D1']
g_att_lut_init = ['operator', 'superstate', 'top-state', 'desired', 'name', 'attribute', 'impasse', 'item']
g_enu_lut_init = ['nil', 'conflict', 'tie', 'no-change', 'operator', 'state']
g_ide_lut = []
g_att_lut = []
g_enu_lut = []


def lut_init(prj_name):
    global g_ide_lut, g_att_lut, g_enu_lut
    
    if (prj_name == 'water-jug'):
        g_ide_lut = g_ide_lut_init + ['J1', 'J2', 'J3', 'K1']
        g_att_lut = g_att_lut_init + ['jug', 'volume', 'contents', 'empty', 'fill-jug', 'empty-jug']
        g_enu_lut = g_enu_lut_init + ['initialize-water-jug', 'water-jug', 'fill', 'empty', 'pour']
    elif (prj_name == 'blocks-world'):
        g_ide_lut = g_ide_lut_init + ['table', 'ontop1', 'ontop2', 'ontop3', 'ontop4', 'ontop5', 'dontop1', 'dontop2', 'dontop3', 'dontop4', 'dontop5', 'blockA', 'blockB', 'blockC', 'blockD', 'blockE']
        g_att_lut = g_att_lut_init + ['object', 'ontop', 'bottom-block', 'clear', 'type', 'inplace-object', 'top-block', 'moving-block', 'destination']
        g_enu_lut = g_enu_lut_init + ['initialize-blocks-world', 'blocks-world', 'table', 'block', 'move-block', 'no']
    elif (prj_name == 'car-ctrl'):
        g_ide_lut = g_ide_lut_init + []
        g_att_lut = g_att_lut_init + ['car', 'road', 'direction', 'left', 'mid', 'right', 'near-left', 'near-mid', 'near-right', 'steer']
        g_enu_lut = g_enu_lut_init + ['initialize-car-ctrl', 'car-ctrl', 'turn-left-obstacle', 'left', 'turn-left-road', 'turn-right-obstacle', 'right', 'turn-right-road', 'forward', 'mid', 'blocked', 'clear']
    elif (prj_name == 'loop'):
        g_ide_lut = g_ide_lut_init + []
        g_att_lut = g_att_lut_init + ['cnt']
        g_enu_lut = g_enu_lut_init + ['initialize-loop', 'loop', 'inc']
    elif (prj_name == 'substa-test'):
        g_ide_lut = g_ide_lut_init + ['W1', 'W2', 'W3', 'W4']
        g_att_lut = g_att_lut_init + ['att1', 'att2', 'att3', 'att4']
        g_enu_lut = g_enu_lut_init + ['S2*O1']


def wme_decode(wme_list):
    assert len(wme_list) == 3
    wme_str = ""
    for i in range(3):
        wme_str += str(wmu_decode(wme_list[i])) + ' '
        # wme_str += wmu_decode(wme_list[i]) + ' '
    wmes = wme_str.split()
    wmes[1] = "\t-- " + wmes[1][1:-1] + wmes[1][-1] + " -->\t"
    return wme_str, ''.join(wmes)


def wmu_decode(wmu_str):
    wmu_int = int(wmu_str, 16)
    wmu_type = (wmu_int & g_type_mask) >> g_cntt_wl
    wmu_cntt = (wmu_int & g_cntt_mask)

    if wmu_type == g_type_ide:
        return str(g_ide_lut[wmu_cntt])
    elif wmu_type == g_type_att:
        return str('^'+g_att_lut[wmu_cntt])
    elif wmu_type == g_type_cst:
        cst_type = (wmu_cntt & g_cst_type_mask) >> g_cst_cntt_wl
        cst_cntt = (wmu_cntt & g_cst_cntt_mask)
        if cst_type == g_cst_enu:
            return str(g_enu_lut[cst_cntt])
        elif cst_type == g_cst_int:
            return str(cst_cntt)
        elif cst_type == g_cst_flt:
            return str(cst_cntt)
        elif cst_type == g_cst_str:
            return str(cst_cntt)
    elif wmu_type == g_type_opr:
        sel_f = wmu_cntt >> g_opr_num_wl    # selected or not
        rule_opr = wmu_cntt ^ (sel_f << g_opr_num_wl)
        rule_num = rule_opr >> (g_cntt_wl - g_rule_num_wl - 1)
        opr_num = rule_opr ^ (rule_num << (g_cntt_wl - g_rule_num_wl - 1))
        return "O" + str(opr_num) + "-" + str(rule_num) + (f"+" if sel_f else "")
    elif wmu_type == g_type_sta:
        return "S"+str(wmu_cntt)
    elif wmu_type == g_type_var:
        rule_num = wmu_cntt >> (g_cntt_wl - g_rule_num_wl)
        var_num = wmu_cntt ^ (rule_num << (g_cntt_wl - g_rule_num_wl))
        return "X" + str(var_num) + "-" + str(rule_num)
    else:
        return "ERROR"


def main():
    f_src = open("wme.txt", 'r')
    f_str = open("wme_str.txt", 'w')
    f_graph = open("wme_graph.md", 'w')
    prj_name = ""
    # prj_name = f_src.readline().strip()
    # f_str.write(prj_name)
    # f_graph.write(prj_name)
    # lut_init(prj_name)
    # print("Project Name:", prj_name)
    
    first_graph = 0
    
    while True:
        line = f_src.readline()
        if len(line) == 0:  # end of file reached
            break
        elif line.startswith("STATE_NAME:"):
            prj_name = line.split()[1]
            f_str.write(f"Project Name: {prj_name}\n")
            f_graph.write(f"Project Name: {prj_name}\n")
            lut_init(prj_name)
            print("Project Name:", prj_name)
            continue
        elif line[0:3] == "WME":
            f_str.write(line)
            if first_graph == 0:
                f_graph.write("# " + line + "```mermaid\ngraph LR\n")
            else:
                f_graph.write("```\n# " + line + "```mermaid\ngraph LR\n")
            if line.split()[-1] == "1:":
                first_graph = 1
            continue
        elif line[0] != '\t':   # this line isn't wme
            f_str.write(line)
            f_graph.write(line)
            continue
        
        wme = line.split()[1:4]
        if int(wme[0],16) == 0: # empty wme
            continue
        
        wme = wme_decode(wme)
        f_str.write(line[0:-1] + "\t\t\t====>\t" + wme[0] + '\n')
        f_graph.write("\t" + wme[1] + '\n')

    f_src.close()
    f_str.close()
    f_graph.close()
    return prj_name


if __name__ == '__main__':
    main()
    # l = [1,2,3,4,5,6]
    # random.shuffle(l)
    # print(l)
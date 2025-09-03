import bin2wme
import compare
import os

SIM_TOP = os.environ.get('SIM_TOP')

prj_name = bin2wme.main().strip()
if SIM_TOP == "test_Chip_Top_3Cases":
    compare.main('ref_3cases_str_9Chip.txt')
else:
    if prj_name == "water-jug":
        if SIM_TOP == "test_Chip_Top":
            compare.main('ref_wj_str_9Chip_2e6Cycles.txt')
        elif SIM_TOP == "test_soar_top":
            compare.main('ref_wj_str_8PM.txt')
            # compare.main('ref_wj_str_1PM.txt')
    elif prj_name == "blocks-world":
        if SIM_TOP == "test_Chip_Top":
            compare.main('ref_bw_str_9Chip_2e6Cycles.txt')
        elif SIM_TOP == "test_soar_top":
            compare.main('ref_bw_str_8PM.txt')
            # compare.main('ref_bw_str_1PM.txt')
    elif prj_name == "loop":
        if SIM_TOP == "test_Chip_Top":
            compare.main('ref_lp_str_9Chip.txt')
        elif SIM_TOP == "test_soar_top":
            compare.main('ref_lp_str_8PM.txt')
            # compare.main('ref_bw_str_1PM.txt')

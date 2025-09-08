import os
import re





#############################  Folder path of the param files  #############################

folder_path = r"ArduCopter"





########################  Setting/Grouping up the param file lists  ########################

def shortname(param_filename):
    param_filename = param_filename.replace(".param", "").replace("param_file_Krishak", "")
    return param_filename


fls = os.listdir(folder_path)
out_fold_path = f"{folder_path}/param_out"
os.makedirs(out_fold_path, exist_ok=True)

print()
print(f"Selected path = {folder_path}")
print(f"Files at this path = {fls}")
print(f"New folder created = {out_fold_path}")


gpname = []
plnames = []
pdnames = []
pd_matchup = {}
for f in fls:
    if "param_generic.param" == f:
        gpname = "param_generic"

    match = re.findall("^param_file_Krishak.*.param", f)
    if len(match) > 0:
        plnames.append(shortname(match[0]))

    delta_match = re.findall("^param_file_Krishak.*_delta.param", f)
    if len(delta_match) > 0:
        pdnames.append(shortname(match[0]))

if len(plnames) > 0:
    if len(pdnames) > 0:
        for fn in pdnames:
            plnames.remove(fn)
        for fn in plnames:
            if (fn.find("_") >= 0):
                plnames.remove(fn)

        for pl in plnames:
            for pd in pdnames:
                if pl in pd:
                    pd_matchup[pd] = pl


print()
print(f"system param list = {plnames}")
print(f"delta param list = {pdnames}")
print(f"delta <-> system param file matchup = {pd_matchup}")





####################  Creating the configuration-wise param files  ########################

for nm in pd_matchup.keys():
    nm_o = nm.replace("_delta", "")
    ip_file_main = f"{folder_path}/param_file_Krishak{pd_matchup[nm]}.param"
    ip_file_dlta = f"{folder_path}/param_file_Krishak{nm}.param"
    op_file_main = f"{folder_path}/param_file_Krishak{nm_o}.param"

    print()
    print(f"Param file for the delta file = {nm}")
    print(ip_file_main)
    print(ip_file_dlta)
    print(op_file_main)

    # reading the configuration's delta params 
    with open(ip_file_dlta, 'r') as fr:
        delta_data = fr.readlines()

    delta_params = {}
    for i in range(len(delta_data)):
        data = str(delta_data[i]).split(',')
        if len(data) == 2:
            delta_params[data[0].strip()] = data[1].strip()
        else:
            print(f"Error: {data}")

    params_list = list(delta_params.keys())
    print()
    print(params_list)
    print(delta_params)

    # writing complete configuration-specific params to the output param file
    with open(op_file_main, 'w') as fw:
        with open(ip_file_main, 'r') as fr:
            all_data = fr.readlines()

            for line_no in range(len(all_data)):
                line_data = all_data[line_no]
                line_split = str(line_data).split(',')
                if len(line_split) == 2:
                    param = line_split[0].strip()
                    value = line_split[1].strip()
                    if param in params_list:
                        print()
                        print(param)
                        indx = params_list.index(param)
                        print(indx)
                        line_data1 = line_data
                        line_data = delta_data[indx]
                        print(f"Original: {line_data1}Modified: {line_data}")
                else:
                    print(f"Error: {line_data}")

                fw.write(line_data)

    plnames.append(nm_o)

plnames = list(set(plnames))





###########################  Creating the final param files  ############################

ip_file_genr = f"{folder_path}/{gpname}.param"
print()
print(f"generic param file = {ip_file_genr}")
for nm in plnames:
    ip_file_main = f"{folder_path}/param_file_Krishak{nm}.param"
    op_file_main = f"{out_fold_path}/K{nm}.param"

    with open(op_file_main, 'w') as fw:
        # writing generic params to the output param file
        with open(ip_file_genr, 'r') as fr:
            all_data = fr.readlines()

            for line_no in range(len(all_data)):
                line_data = all_data[line_no]
                fw.write(line_data)

        # writing system/configuration-specific params to the output param file
        with open(ip_file_main, 'r') as fr:
            all_data = fr.readlines()

            for line_no in range(len(all_data)):
                line_data = all_data[line_no]
                fw.write(line_data)

    print()
    print(f"Input file: {ip_file_main}")
    print(f"Created file: {op_file_main}")
print()
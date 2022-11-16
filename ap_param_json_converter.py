import json
import os

# Input Parameter file name
fileName = "ArduCopter/param_file.param"
TagName  = os.environ['PARAM_FNAME']

# extract param versions
splitByDot = TagName.split(".")
splitByDash = splitByDot[0].split("_")

if len(splitByDash) == 3:
    param_file_ap_version = "commit: " + splitByDash[2]
elif len(splitByDash) == 6:
    param_file_ap_version = splitByDash[2] + "." + splitByDash[3] + "." + splitByDash[4] + " " + splitByDash[5]
else:
    param_file_ap_version = "-unknown-"

print(f"Generating param file for AP version " + param_file_ap_version)

# Create Empty Dirctory
mainData = {}

# Store the version
mainData["VERSION"] = {}
mainData["VERSION"]["ARDUPILOT"] = param_file_ap_version
mainData["VERSION"]["PARAMETER"] = "v1" # =v1, since it is the default version
                                        #      will get incremented only if there are parameter setup revisions

# Create empty params file
mainData["PARAMETERS"] = {}

# Open param file
with open(fileName, 'r') as f:
    
    # Read every line
    for line in f:
        
        # Remove empty spaces
        line = line.strip()
        
        # If line is empty ignore the line
        if line != "":
            # Split the line using ","
            splittedLine = line.split(",")
            
            #  Check if splitted line have only two parts.
            # First part is name of the parameters
            # Second part is value of parameter
            if len(splittedLine) == 2:
                # Create empty directory
                mainData["PARAMETERS"][splittedLine[0]] = {}
                # Store value
                mainData["PARAMETERS"][splittedLine[0]]["VAL"] = float(splittedLine[1].strip())
                # Standard values as of now
                mainData["PARAMETERS"][splittedLine[0]]["UPDATE"] = True
                mainData["PARAMETERS"][splittedLine[0]]["LIMIT"] = "=="

# convert into JSON
output = json.dumps(mainData, indent=4)

with open(splitByDot[0] + ".json", "w") as f:
    f.write(output)
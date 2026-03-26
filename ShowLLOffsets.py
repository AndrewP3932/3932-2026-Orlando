import json


# "rsf": -0.0254,
# "rspitch": 24,
# "rsroll": 0,
# "rss": -0.1405,
# "rsu": 0.46355,
# "rsyaw": 180,

parms = ["rsf", "rss", "rsu", "rspitch", "rsroll", "rsyaw", "exposure", "botlength", "botwidth"]

def show(file_path):
  try:
    print("File:", file_path)
    # Open and read the JSON file
    with open(file_path, 'r', encoding='utf-8') as file:
        data = json.load(file)
    for p in parms:
       print("%s:%s" % ( p, data[p]))
    print(" ")
  except FileNotFoundError:
    print(f"Error: File '{file_path}' not found.")
  except json.JSONDecodeError:
    print("Error: Invalid JSON format in the file.")
  except Exception as e:
    print(f"An unexpected error occurred: {e}")
    
    
files = ["LL-right-3-16.vpr","LL-rear-3-16.vpr",
        ]
for file in files:
  show(file)

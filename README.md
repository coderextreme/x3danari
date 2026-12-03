Quick start on Linux Mint 22.3:
```
python -m venv venv
source venv/bin/activate
source venv/Scripts/activate
pip install -r requirements.txt
sudo apt update && sudo apt install python3-tk
```
Then:
```
export ANARI_DEVICE=helide
python x3danari.py
```

I using this project as an exploration of animating Humanoid Animation models written to follow the x3d (x3dpsail) python package.  The models aren't written in USD or glTF, they are written in python.  This is a fairly immature project currently, and I don't have many examples yet.  Skinned models with indexed face sets are processed with x3danari.py and non-skinned HAnim geometry (a few geometric shapes) are processed by x3danari.py.  Models are currently constrained to a menu section, but feel free to add your own in the x3danari.py file.

Update: I had put the images in the images folder, but I forgot to test adequately apparently.

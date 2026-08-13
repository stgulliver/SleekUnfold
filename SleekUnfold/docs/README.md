========================================================================
                      SLEEKUNFOLD 1.2 FOR FUSION 360
========================================================================

Description:
SleekUnfold 1.2 unwraps developable and non-developable 3D surface faces 
into 2D sketch profiles in Autodesk Fusion 360 with live viewport 
graphics preview and direct execution limited to one face.

------------------------------------------------------------------------
FEATURES:
------------------------------------------------------------------------
- Real-Time Live Viewport Preview: Bright electric cyan line graphics preview 
  appears live in the viewport as soon as a face is selected or the slider is moved.
- Smart Linearity RDP Point Reduction: Straight edges are automatically 
  simplified to EXACTLY 2 CONTROL POINTS, making sketch editing blazingly fast.
- Exact 1:1 CAD Arc-Length & Width Preservation: Uses Fusion 360's exact CAD 3D 
  kernel evaluator (getLengthAtParameter) to enforce 100% 1:1 length and width 
  accuracy across all edges.
- 1:1 Affine Inner Feature Anchoring: Inner loops (holes, slots, cutouts) are 
  projected in the exact local coordinate frame of the outer boundary.
- Automatic Sequential Sketch Naming: Output sketches are named unfold1, unfold2, 
  unfold3, etc.

------------------------------------------------------------------------
INSTALLATION INSTRUCTIONS (Windows & macOS)
------------------------------------------------------------------------

METHOD 1: Easy Installation via Fusion 360 GUI
1. Open Autodesk Fusion 360.
2. Go to the top menu: UTILITIES > Add-Ins > Scripts and Add-Ins (or press Shift + S).
3. Select the 'Add-Ins' tab at the top of the dialog.
4. Click the '+' and select "Script or add-in from device".
5. Browse and select the 'SleekUnfold' folder.
6. Click 'Select Folder'.
7. 'SleekUnfold 1.2' will now appear in your list. Select it and click 'Run'.
8. Check the box 'Run on Startup' if you want it loaded automatically every time.

------------------------------------------------------------------------
METHOD 2: Manual Folder Copy
If you prefer copying the folder directly to Fusion's Add-Ins directory:

• Windows Path:
  %appdata%\Autodesk\Autodesk Fusion 360\API\AddIns\

• macOS Path:
  ~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/

Paste the 'SleekUnfold' folder inside the AddIns folder, then restart Fusion 360 or run it from Utilities > Scripts & Add-Ins.

##############################################################################
##                                                                          ##
##   !!!  WORK IN PROGRESS - THIS IS *NOT* DONE  !!!                       ##
##                                                                          ##
##   ALL functionality, UI and logic WILL CHANGE throughout development.    ##
##   Expect missing features, rough edges and bugs. Nothing here is final.  ##
##                                                                          ##
##############################################################################

RA2 Viewer
==========

A fan-made viewer / front end for Robot Arena 2. It reads YOUR copy of the game's files; it contains none of the original art or code.

Install
-------
Copy ra2_viewer.exe and the ra2_viewer_data folder into either:
  * your Robot Arena 2 folder (next to "Robot Arena 2.exe"), or
  * a new sub-folder inside it, e.g. "Robot Arena 2\RA2_Viewer\".
Then run ra2_viewer.exe. Nothing in your game folder is modified.

The viewer looks for the game folder (the one containing Components, AI and Arenas) in its own folder and up to a few
folders above it. If it lives somewhere else, set the run argument:   ra2_viewer.exe --assets "C:\path\to\Robot Arena 2"

Several copies / mods
---------------------
If more than one Robot Arena 2 folder is found (in the viewer's folder, its parent folders, or their sub-folders), a
start-up window lists each one with its team and component counts. Pick one and press Load. You can also drag any other
game folder onto that window to add it (it is remembered in ra2_viewer_installs.txt next to the exe).

## SO FAR, NOTHING OTHER THAN STOCK HAS BEEN TESTED. CORE FUNCTIONALITY FOR DSL AND OTHER MODDED ROBOTS IS CURRENTLY BROKEN !!!##

Controls
--------
Menu: pick an arena and fill the four opponent slots (Choose / Random / Empty). Random picks match the weight class of slot 1.
In a match view: LMB orbit, wheel zoom, Space auto-orbit, 1-4 focus a bot, 0 overview, C chassis, M show meshes
(smartzones, grip zones, collision), Esc back.

Command line (optional)
-----------------------
  ra2_viewer.exe [bot.bot] [--arena file.gmf] [--assets DIR] [--data DIR] [--meshes] [--ghost] [--four] [--pitch (value)] [--yaw (value)] [--overview]

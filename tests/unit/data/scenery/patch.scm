// a scenery file as the editor saves it: only the values of the nodes changed in the editor are written anew
/* the comments, the tabs, the case of the keywords
   and what the editor doesn't know are kept as they are */

node	-1 0 lamp_1 model 120.500 4.250 -310.125 90.000 lampa.t3d none endmodel
NODE -1 0 Lamp_2 Model  1.5 2 3  45 "lampa wysoka.t3d" #lampa.tga lights 1 0 Endmodel
node -1 0 tree model 10.000 0.000 20.000 0.000 drzewo.t3d none angles 5.000 30.000 0.000 scale 2.000 2.000 2.000 endmodel
// node -1 0 commented model 0 0 0 0 nic.t3d none endmodel
node -1 0 cell_1 memcell 15.000 1.000 -2.000 "text with spaces" 1 0 track_a endmemcell
node -1 0 l1 eventlauncher 7.000 0.500 8.000 50 none 0 event_1 end
node -1 0 track_b track normal 100 1.435 0.2 25 20 0 flat vis
rail_screw.mat 4 rail_screw.mat 0 0 0
0 0 0 0 0 0 0 0 100 0 0 0 0 0 0 0 0
endtrack ; trailing statement

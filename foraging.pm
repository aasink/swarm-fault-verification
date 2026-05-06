dtmc

// # of robots
const int N = 3;                  
// grid size S -> SxS
const int GRID_SIZE = 5;              

// x,y of home base
const int BASE_X = 0;           
const int BASE_Y = 0;       

// x,y of target
const int TARGET_X = 3;         
const int TARGET_Y = 4;

const bool R1_FAULTY = false;
const bool R2_FAULTY = false;
const bool R3_FAULTY = false;

// status of target -> 0: target not found, 1: robot picked up target, 2: returned target to base
global target_status : [0..2] init 0;   

module robot1
    // robot position -> init to base
    r1_x : [0..GRID_SIZE-1] init 0;
    r1_y : [0..GRID_SIZE-1] init 0;
    // robot state -> 0: exploring, 1: return with target, 2: returning to base, 3: done, 4: faulty
    r1_s : [0..4] init R1_FAULTY ? 4 : 0;       


    // exploring state -> move randomly
    [] r1_s=0 & target_status=0 & !(r1_x=TARGET_X & r1_y=TARGET_Y) ->
        // move randomly
        0.25 : (r1_x'=max(r1_x-1,0)) + 
        0.25 : (r1_x'=min(r1_x+1,GRID_SIZE-1)) + 
        0.25 : (r1_y'=max(r1_y-1,0)) +
        0.25 : (r1_y'=min(r1_y+1,GRID_SIZE-1));

    // target retrieved by another swarm member -> return to base
    [] r1_s=0 & target_status=1 ->
        1.0 : (r1_s'=2);
    
    // target already returned -> done
    [] r1_s=0 & target_status=2 ->
        1.0 : (r1_s'=3);
    
    // reached target -> target retrived & return to base w/ target
    [] r1_s=0 & target_status=0 & (r1_x=TARGET_X & r1_y=TARGET_Y) ->
        1.0 : (r1_s'=1) & (target_status'=1);

    // return to base
    [] (r1_s=1 | r1_s=2) & !(r1_x=BASE_X & r1_y=BASE_Y) & target_status<2 ->
        // move to base
        0.25 : (r1_x'=max(r1_x-1,0)) + 
        0.25 : (r1_x'=min(r1_x+1,GRID_SIZE-1)) + 
        0.25 : (r1_y'=max(r1_y-1,0)) +
        0.25 : (r1_y'=min(r1_y+1,GRID_SIZE-1));

    // reached base -> set to done
    [] r1_s=2 & (r1_x=BASE_X & r1_y=BASE_Y) ->
        1.0 : (r1_s'=3);

    // target returned  to base -> to done & target returned
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) ->
        1.0 : (r1_s'=3) & (target_status'=2);

    // target already returned, still moving -> just go to done
    [] (r1_s=1 | r1_s=2) & target_status=2 & !(r1_x=BASE_X & r1_y=BASE_Y) ->
        1.0 : (r1_s'=3);

    // done -> stay done
    [] r1_s=3 ->
        1.0 : (r1_s'=3);

    // faulty -> do nothing
    [] r1_s=4 ->
        1.0 : (r1_s'=4);

endmodule

module robot2 = robot1 
[
    r1_x=r2_x, r1_y=r2_y, r1_s=r2_s, R1_FAULTY=R2_FAULTY
] 
endmodule

module robot3 = robot1 
[
    r1_x=r3_x, r1_y=r3_y, r1_s=r3_s, R1_FAULTY=R3_FAULTY
] 
endmodule

// count steps until task complete
rewards "steps"
    target_status < 2 : 1;
endrewards
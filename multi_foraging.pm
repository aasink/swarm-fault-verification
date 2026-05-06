dtmc

// # of robots
const int N = 3;                  
// grid size S -> SxS
const int GRID_SIZE = 5;              

// x,y of home base
const int BASE_X = 0;           
const int BASE_Y = 0;       

// x,y of targets
const int TARGET1_X = 3;         
const int TARGET1_Y = 4;
const int TARGET2_X = 2;
const int TARGET2_Y = 2;
const int TARGET3_X = 0;
const int TARGET3_Y = 4;

const bool R1_FAULTY = true;
const bool R2_FAULTY = true;
const bool R3_FAULTY = false;

// status of targets -> 0: target not found, 1: robot picked up target, 2: returned target to base
global target1_status : [0..2] init 0;   
global target2_status : [0..2] init 0;
global target3_status : [0..2] init 0;

module robot1
    // robot position -> init to base
    r1_x : [0..GRID_SIZE-1] init 0;
    r1_y : [0..GRID_SIZE-1] init 0;
    // robot state -> 0: exploring, 1: return with target, 2: returning to base, 3: done, 4: faulty
    r1_s : [0..4] init R1_FAULTY ? 4 : 0;       
    // which target being carried 0: none, 1, 2, 3
    r1_t : [0..3] init 0;

    // exploring state -> move randomly
    [] r1_s=0 & (target1_status=0 | target2_status=0 | target3_status=0) & !(target1_status=0 & r1_x=TARGET1_X & r1_y=TARGET1_Y) & !(target2_status=0 & r1_x=TARGET2_X & r1_y=TARGET2_Y) & !(target3_status=0 & r1_x=TARGET3_X & r1_y=TARGET3_Y) ->
        // move randomly
        0.25 : (r1_x'=max(r1_x-1,0)) + 
        0.25 : (r1_x'=min(r1_x+1,GRID_SIZE-1)) + 
        0.25 : (r1_y'=max(r1_y-1,0)) +
        0.25 : (r1_y'=min(r1_y+1,GRID_SIZE-1));

    // targets retrieved by other swarm members -> return to base
    [] r1_s=0 & target1_status>0 & target2_status>0 & target3_status>0 & !(target1_status=2 & target2_status=2 & target3_status=2) ->
        1.0 : (r1_s'=2);
    
    // targets already returned -> done
    [] r1_s=0 & (target1_status=2 & target2_status=2 & target3_status=2) ->
        1.0 : (r1_s'=3);
    
    // reached target1 -> target1 retrived & return to base w/ target1
    [] r1_s=0 & target1_status=0 & (r1_x=TARGET1_X & r1_y=TARGET1_Y) ->
        1.0 : (r1_s'=1) & (target1_status'=1) & (r1_t'=1);

    // reached target2 -> target2 retrived & return to base w/ target2
    [] r1_s=0 & target2_status=0 & (r1_x=TARGET2_X & r1_y=TARGET2_Y) ->
        1.0 : (r1_s'=1) & (target2_status'=1) & (r1_t'=2);

    // reached target3 -> target3 retrived & return to base w/ target3
    [] r1_s=0 & target3_status=0 & (r1_x=TARGET3_X & r1_y=TARGET3_Y) ->
        1.0 : (r1_s'=1) & (target3_status'=1) & (r1_t'=3);

    // return to base
    [] (r1_s=1 | r1_s=2) & !(r1_x=BASE_X & r1_y=BASE_Y)  -> 
        // move to base
        0.25 : (r1_x'=max(r1_x-1,0)) + 
        0.25 : (r1_x'=min(r1_x+1,GRID_SIZE-1)) + 
        0.25 : (r1_y'=max(r1_y-1,0)) +
        0.25 : (r1_y'=min(r1_y+1,GRID_SIZE-1));

    // reached base -> back to explring if targets still left
    [] r1_s=2 & (r1_x=BASE_X & r1_y=BASE_Y) & (target1_status=0 | target2_status=0 | target3_status=0) ->
        1.0 : (r1_s'=0);

    // reached base empty -> done if all targets returned
    [] r1_s=2 & (r1_x=BASE_X & r1_y=BASE_Y) & (target1_status>0 & target2_status>0 & target3_status>0) ->
        1.0 : (r1_s'=3);

    // target1 returned  to base & other targets returned -> to done & target1 returned
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=1 & (target2_status=2 & target3_status=2) ->
        1.0 : (r1_s'=3) & (target1_status'=2) & (r1_t'=0);
    
    // target2 returned to base & other targets returned-> to done & target2 returned
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=2 & (target1_status=2 & target3_status=2) ->
        1.0 : (r1_s'=3) & (target2_status'=2) & (r1_t'=0);
    
    // target3 returned to base & other targets returned -> to done & target3 returned
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=3 & (target1_status=2 & target2_status=2) ->
        1.0 : (r1_s'=3) & (target3_status'=2) & (r1_t'=0);

    // target1 returned  to base & other targets not returned -> target1 returned & explore
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=1 & !(target2_status=2 & target3_status=2) ->
        1.0 : (r1_s'=0) & (target1_status'=2) & (r1_t'=0);
    
    // target2 returned to base & other targets not returned-> target2 returned & explore
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=2 & !(target1_status=2 & target3_status=2) ->
        1.0 : (r1_s'=0) & (target2_status'=2) & (r1_t'=0);
    
    // target3 returned to base & other targets noto returned -> target3 returned & explore
    [] r1_s=1 & (r1_x=BASE_X & r1_y=BASE_Y) & r1_t=3 & !(target1_status=2 & target2_status=2) ->
        1.0 : (r1_s'=0) & (target3_status'=2) & (r1_t'=0);

    // target already returned, still moving -> just go to done
    //[] (r1_s=1 | r1_s=2) & (target1_status=2 & target2_status=2 & target3_status=2) & !(r1_x=BASE_X & r1_y=BASE_Y) ->
    //    1.0 : (r1_s'=3);

    // done -> stay done
    [] r1_s=3 ->
        1.0 : (r1_s'=3);

    // faulty -> do nothing
    [] r1_s=4 ->
        1.0 : (r1_s'=4);

endmodule

module robot2 = robot1 
[
    r1_x=r2_x, r1_y=r2_y, r1_s=r2_s, r1_t=r2_t, R1_FAULTY=R2_FAULTY
] 
endmodule

module robot3 = robot1 
[
    r1_x=r3_x, r1_y=r3_y, r1_s=r3_s, r1_t=r3_t, R1_FAULTY=R3_FAULTY
] 
endmodule


// count steps until task complete
rewards "steps"
    !(target1_status=2 & target2_status=2 & target3_status=2) : 1;
endrewards
/* firebot.h - every number you may need to change is in this file. */
#ifndef FIREBOT_H
#define FIREBOT_H

/* ---- Fire sensors (0..4095, bigger = stronger fire) --------------------
 * Rule: room reading < GONE < SEEN < NEAR.  While stopped, key # raises and
 * key * lowers all three by 100 until the next reset.                       */
#define FB_FIRE_SEEN       1200     /* above this = there is a fire          */
#define FB_FIRE_GONE       1000     /* below this = the fire is out          */
#define FB_FIRE_NEAR       1900     /* above this = close enough to spray    */
#define FB_SIDE_MARGIN      100     /* a side must beat the centre by this   */

/* ---- Distance ----------------------------------------------------------- */
#define FB_STOP_CM            7     /* obstacle: searching stops this close  */
#define FB_SPRAY_CM          10     /* fire: stop and spray this close       */

/* ---- Wheels (0..1000 = 0..100 % power) ---------------------------------- */
#define FB_SPEED_DRIVE      900     /* straight, forward and back            */
#define FB_TURN_OUTER      1000     /* turning: wheels on the outside        */
#define FB_TURN_INNER       300     /* turning: wheels on the inside.
                                       Smaller = sharper turn                */

/* ---- Search: length of each move in milliseconds ------------------------- */
#define FB_LOOK_MS         1000     /* stand still and look between moves    */
#define FB_FORWARD_MS      2500
#define FB_BACK_MS         1500
#define FB_LEFT_MS         2000
#define FB_RIGHT_MS        3500     /* longer than left, so the robot slowly
                                       turns and looks at the whole room     */

/* ---- Spray ---------------------------------------------------------------- */
#define FB_OUT_MS          1500     /* reading must stay low this long       */
#define FB_SPRAY_MAX_MS   10000     /* then pump rests, robot aims again     */
#define FB_LOST_MS         1000     /* fire lost this long = search again    */

/* ---- Nozzle servo --------------------------------------------------------- */
#define FB_NOZZLE_LEFT       55     /* degrees */
#define FB_NOZZLE_CENTRE     90
#define FB_NOZZLE_RIGHT     125
#define FB_NOZZLE_SWEEP      20     /* swings this far each way while spraying */

/* ---- If something is the wrong way round, change 0 <-> 1 here ------------- */
#define FB_SWAP_IR_SIDES      1     /* left and right fire sensors swapped   */
#define FB_SERVO_FLIP         0     /* nozzle turns to the wrong side        */
#define FB_LEFT_REVERSED      0     /* left wheels run backward              */
#define FB_RIGHT_REVERSED     1     /* right wheels run backward             */
#define FB_FLAME_ACTIVE_LOW   1     /* 0 if numbers go DOWN near a fire      */

/* ---- Called from main.c --------------------------------------------------- */
void FB_Init(void);   /* USER CODE BEGIN 2 */
void FB_Loop(void);   /* USER CODE BEGIN 3 */

#endif

/* ======================================================================= *\
Usando el código presentado en el último ejemplo como punto de partida, 
se pide desarrollar un esquema de monitorización que permita balancear 
la carga computacional en el microcontrolador y llevarla a una condición 
“óptima”, definida como aquella en la que la utilización del procesador 
no supera el 85% (15% del tiempo en la tarea idle/loop) y las tareas se 
ejecutan respetando el periodo establecido, pero con el máximo posible 
de intensidad computacional.
Veamos algunos detalles e ideas:
* A diferencia del ejemplo anterior, en el que usábamos una intensidad 
  fija para cada hebra o tarea, definida mediante el vector 
  threadLoad[NUM_THREADS], ahora cada tarea dispondrá de un rango 
  ajustable de intensidad o carga computacional y será necesario 
  declarar un valor mínimo y otro máximo.
* Se recomienda comenzar verificando que se respetan las frecuencias 
  de operación de cada hebra de trabajo con las hebras configuradas al
  valor mínimo de intensidad o carga (mínimo consumo de tiempo de procesador).
* Una vez “estabilizado” el periodo/frecuencia de repetición de las hebras,
  la hebra top puede ajustar de forma cíclica la intensidad de carga de cada 
  hebra y evaluar la nueva configuración verificando que:
  
  a) Se respetan las frecuencias de repetición de las hebras.
  
  b) No se supera el umbral de carga del sistema

  En caso contrario, deberá reducirse la intensidad computacional 
  de las hebras y revaluar la situación.

* Extra: • Contemplar la posibilidad de que el tiempo de procesador de
  cada hebra pueda incluir un cierto porcentaje de carga variable (aleatoria). 
  En este supuesto, el margen que se ha reservado de tiempo de CPU debería 
  servir para absorber estos “picos” momentáneos de carga. 
  Es evidente que este supuesto exige cierta tolerancia o histéresis 
  para distinguir sobrecargas puntuales de otras situaciones de sobrecarga 
  permanente, entendiendo como sobrecarga aquella situación en la que el uso 
  de procesador sobrepasa el umbral establecido (p.e. del 85%).
\* ======================================================================= */ 
#include <ChRt.h>
#include <math.h>

#define NUM_THREADS   5  // Three working threads + loadEstimator (top) + 
                         // loop (as the idle thread)
                         // TOP thread is thread with id 0

// new
#define MAX_ITERS 20
volatile float calibration_inputs[MAX_ITERS];
volatile float calibration_loads[MAX_ITERS];
volatile int calibration_for_skip_iter = 0;
volatile bool skipping = true;
volatile bool calibrating = false;
volatile int iter = 0;
volatile bool correcting = false;

volatile float TABLE[MAX_ITERS][MAX_ITERS];
float input_all[MAX_ITERS];
float load_all[MAX_ITERS];
volatile int n_valid = 0;

void addUnique(float x, float y) {
  // Evita duplicados exactos
  for (int i = 0; i < n_valid; i++) {
    if (fabs(input_all[i] - x) < 0.0001 && fabs(load_all[i] - y) < 0.0001) return;
  }
  input_all[n_valid] = x;
  load_all[n_valid]  = y;
  n_valid++;
}

void newtonDifferences(float x[], float y[], int n) {
  // Inicializa primera columna con y[]
  for (int i = 0; i < n; i++) {
    TABLE[i][0] = y[i];
  }

  // Calcula diferencias divididas
  for (int j = 1; j < n; j++) {
    for (int i = 0; i < n - j; i++) {
      TABLE[i][j] = (TABLE[i+1][j-1] - TABLE[i][j-1]) / (x[i+j] - x[i]);
    }
  }
}

// ====== Imprimir polinomio ======
void printNewtonPolynomial() {
  SerialUSB.println("\nPolinomio de Newton:");
  SerialUSB.print("P(x) = ");
  for (int i = 0; i < n_valid; i++) {
    // coeficiente
    if (i > 0 && TABLE[0][i] >= 0) SerialUSB.print("+");
    SerialUSB.print(TABLE[0][i], 6);

    // producto (x - xj)
    for (int j = 0; j < i; j++) {
      SerialUSB.print("*(x - ");
      Serial.print(input_all[j], 6);
      SerialUSB.print(")");
    }

    if (i < n_valid-1) SerialUSB.print(" ");
  }
  SerialUSB.println();
}


float evalInput(float x){
  return newtonEval(input_all, n_valid, x);
}

// --- Evalúa el polinomio en un punto usando las diferencias ---
float newtonEval(float x[], int n, float xp) {
  float result = TABLE[0][0];
  float term = 1.0;
  for (int i = 1; i < n; i++) {
    term *= (xp - x[i-1]);
    result += term * TABLE[0][i];
  }
  return result;
}

// ============================================================
// Busca x tal que evalInput(x) ≈ targetY
// Supone que evalInput(x) es una función monótonamente creciente
// ============================================================

float findXforY(float targetY, float x0, float y0, float step = 1.0,
                int maxExpand = 50, int maxIter = 60, float tol = 1e-4) {
  //  Determinar dirección de búsqueda
  float fx0 = y0 - targetY;
  float dir = (fx0 < 0) ? 1.0 : -1.0;  // si y0 < targetY, busca hacia la derecha

  float a = x0;
  float fa = fx0;
  float b = x0 + dir * step;
  float fb = evalInput(b) - targetY;

  // Expandir intervalo hasta acotar el objetivo
  int k = 0;
  while (fa * fb > 0 && k < maxExpand) {
    a = b;
    fa = fb;
    b = a + dir * step;
    fb = evalInput(b) - targetY;
    k++;
  }

  // Si no se logró acotar, devolver NaN
  if (fa * fb > 0) return NAN;

  // Bisección
  for (int i = 0; i < maxIter; i++) {
    float m  = 0.5f * (a + b);
    float fm = evalInput(m) - targetY;

    if (fabs(fm) < tol || fabs(b - a) < tol)
      return m;

    if (fa * fm <= 0) {
      b = m;
      fb = fm;
    } else {
      a = m;
      fa = fm;
    }
  }

  return 0.5f * (a + b); // última aproximación
}


//------------------------------------------------------------------------------
// Parametrization
//------------------------------------------------------------------------------
#define USE_DOUBLE    FALSE   // Change to TRUE to use double precision (heavier)

#define CYCLE_MS      1000


char thread_name[NUM_THREADS][15] = { "top", 
                                       "worker_1", "worker_2", "worker_3",
                                       "idle" };

volatile uint32_t threadPeriod_ms[NUM_THREADS] = { CYCLE_MS, 200, 100, 200, 0 };
volatile int threadLoad[NUM_THREADS] = {0, 50, 50, 50, 0};

volatile uint32_t threadEffectivePeriod_ms[NUM_THREADS] = { 0, 0, 0, 0, 0 };
volatile uint32_t threadCycle_ms[NUM_THREADS] = { 0, 0, 0, 0, 0 };

// Struct to measure the cpu load using the ticks consumed by each thread
typedef struct {
  thread_t * thd;
  systime_t lastSampleTime_i;
  sysinterval_t lastPeriod_i;
  sysinterval_t ticksTotal;
  sysinterval_t ticksPerCycle;
  float loadPerCycle_per;
} threadLoad_t;

typedef struct {
  threadLoad_t threadLoad[NUM_THREADS];
  uint32_t idling_per;
} systemLoad_t;

systemLoad_t sysLoad;

float sigmoide(float x) {
  return 85.0 / (1.0 + expf(-0.1 * (x - 42.5)));
}

float sigmoideTanh(float x) {
  return (85.0 / 2.0) * (1.0 + tanhf(0.1 * (x - (85.0 / 2.0))));
}

//------------------------------------------------------------------------------
// Load estimator (top)
// High priority thread that executes periodically
/*
  CPU_idle = 100% - (CPU_worker_1 + CPU_worker_2 + CPU_worker_3)
  CPU_worker_n = 100*worker_n_ticksPerCycle/suma(threads_*_ticksPerCycle)
*/
//------------------------------------------------------------------------------
BSEMAPHORE_DECL(top_sem, true);
static THD_WORKING_AREA(waTop, 256);

static THD_FUNCTION(top, arg) 
{
  (void)arg;
  bool ledState = LOW;

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, ledState);

  // Initialize sysLoad struct
  memset(&sysLoad, 0, sizeof(sysLoad));

  systime_t lastTime_i = 0;
  systime_t period_i = TIME_MS2I(CYCLE_MS);
  
  // Reset top_sem as "taken"
  chBSemReset(&top_sem, true);

  while (!chThdShouldTerminateX()) { // => loop(){}
    
    // Wait a certain amount of time
    // chThdSleepMilliseconds(CYCLE_MS);
    systime_t deadline_i = lastTime_i + period_i;
    if (deadline_i > chVTGetSystemTimeX()) {
      chBSemWaitTimeout(&top_sem, sysinterval_t(deadline_i - chVTGetSystemTimeX()));
    }
    
    // Accumulated ticks for this cycle
    uint32_t accumTicks = 0;
    
    // This assumes that no other thread will accumulate ticks during this sampling
    // so we can use this timestamp for all threads 
    lastTime_i = chVTGetSystemTimeX();

    // tid starts at 1 because we do not include this thread (top)
    for (int tid = 1; tid < NUM_THREADS; tid++) {
      threadLoad_t * thdLoad = &(sysLoad.threadLoad[tid]);
      thdLoad->lastSampleTime_i = lastTime_i;
      systime_t ticks = chThdGetTicksX(thdLoad->thd);
/*     
      SerialUSB.print(tid);
      SerialUSB.print(" ");
      SerialUSB.println(ticks);
*/
      thdLoad->ticksPerCycle = ticks - thdLoad->ticksTotal;
      thdLoad->ticksTotal = ticks;
      accumTicks += thdLoad->ticksPerCycle;
    }

    SerialUSB.print("threadLoad[1-3]: ");
    for (int i = 1; i < 4; i++) {
      SerialUSB.print(threadLoad[i]);
      SerialUSB.print(" ");
    }
    SerialUSB.println();
    float load = 0.0;
    for (int tid = 1; tid < NUM_THREADS; tid++) {
      threadLoad_t * thdLoad = &sysLoad.threadLoad[tid];
      thdLoad->loadPerCycle_per = (100 * (float)thdLoad->ticksPerCycle) / accumTicks;
      SerialUSB.print(thread_name[tid]);
      SerialUSB.print("  ticks(last cycle): ");
      SerialUSB.print(thdLoad->ticksPerCycle);
      SerialUSB.print("  CPU(%): ");
      SerialUSB.print(thdLoad->loadPerCycle_per);
      SerialUSB.print("   Cycle duration(ms): ");
      SerialUSB.print(threadCycle_ms[tid]);
      SerialUSB.print("  period(ms): ");
      SerialUSB.print(threadEffectivePeriod_ms[tid]);
      if(tid<4){
        load += thdLoad->loadPerCycle_per;
        SerialUSB.print(" cummulative load: ");
        SerialUSB.println(load);
        }
    }
    SerialUSB.println();
      threadLoad_t * thdLoad = &sysLoad.threadLoad[4];
      SerialUSB.println("idle thread using too much CPU. Correcting");

      if (skipping) {
        SerialUSB.print("iter to skip: "); SerialUSB.println(calibration_for_skip_iter);
        SerialUSB.print("worker input: "); SerialUSB.println(threadLoad[1]);
        SerialUSB.print("load: "); SerialUSB.println(load);
        calibration_inputs[calibration_for_skip_iter] = threadLoad[1];
        calibration_loads[calibration_for_skip_iter] = load;
        if (load>=60.0) {
          calibrating = true;
          skipping = false;
          SerialUSB.println("expected to enter transition");SerialUSB.println();
        }
        if (!calibrating){
          SerialUSB.print("skipping iter: ");SerialUSB.println(calibration_for_skip_iter);
          float prev = threadLoad[1];
          for (int i = 1; i < 4; i++) {
            threadLoad[i] = prev*1.5;
          }
          calibration_for_skip_iter++;
        }
        
      } else if(calibrating) {
        // calibrating
        SerialUSB.print("input: ");
        for (int i=0;i<5;i++){
          SerialUSB.print(calibration_inputs[i]);SerialUSB.print(", ");
        }
        SerialUSB.println();
        SerialUSB.print("load: ");
        for (int i=0;i<5;i++){
          SerialUSB.print(calibration_loads[i]);SerialUSB.print(", ");
        }
        SerialUSB.println();
        SerialUSB.println();
        for (int i = 0; i <= calibration_for_skip_iter; i++) {
          if (calibration_inputs[i] != 0.0)
            addUnique(calibration_inputs[i], calibration_loads[i]);
        }

        SerialUSB.println("Pares únicos (input, load):");
        for (int i = 0; i < n_valid; i++) {
          SerialUSB.print(input_all[i]); SerialUSB.print(" , ");
          SerialUSB.println(load_all[i]);
        }

        newtonDifferences(input_all, load_all, n_valid);
        // Mostrar coeficientes
        SerialUSB.println("\nCoeficientes de Newton (diferencias divididas):");
        for (int i = 0; i < n_valid; i++) {
          SerialUSB.print("a"); SerialUSB.print(i); SerialUSB.print(" = ");
          SerialUSB.println(TABLE[0][i], 6);
        }

        printNewtonPolynomial();
        calibrating = false;
        correcting = true;

        float closer = findXforY(85.0,168.0,66.47,5.0);
        if (!isnan(closer)) {
          Serial.print("closer x ≈ "); Serial.println(closer, 4);
          Serial.print("evalInput(x) ≈ "); Serial.println(evalInput(closer), 4);
        } else {
          Serial.println("No se pudo acotar la solución.");
          closer = 200.0;
        }
        for (int i=1;i<4;i++){
          threadLoad[i]=closer; // estimated
        }
      } else {
        float input = threadLoad[1];
        SerialUSB.print("iter: ");SerialUSB.println(iter);
        SerialUSB.print("input: ");SerialUSB.println(input);
        SerialUSB.print("load: ");SerialUSB.println(load);

        if (load-85.0>1.0) {
          for (int i=1;i<4;i++){
            threadLoad[i]=input - 1; 
          }
        } else if (85.0 - load > 1.0) {
          for (int i=1;i<4;i++){
            threadLoad[i]=input + 1; 
          }
        }
        iter++;
      }

    // Switch the led state
    ledState = (ledState == HIGH) ? LOW : HIGH;
    digitalWrite(LED_BUILTIN, ledState);
  }
}

//------------------------------------------------------------------------------
// Worker thread executes periodically
//------------------------------------------------------------------------------
static THD_WORKING_AREA(waWorker1, 256);
static THD_WORKING_AREA(waWorker2, 256);
static THD_WORKING_AREA(waWorker3, 256);

static THD_FUNCTION(worker, arg) 
{
  int worker_ID = (int)arg;
  sysinterval_t period_i = TIME_MS2I(threadPeriod_ms[worker_ID]);
  systime_t deadline_i = chVTGetSystemTimeX();
  systime_t lastBeginTime_i = 0;
  
  while (!chThdShouldTerminateX()) {
    systime_t beginTime_i = chVTGetSystemTimeX();
    threadEffectivePeriod_ms[worker_ID] = TIME_I2MS(beginTime_i - lastBeginTime_i);
    
    int niter = threadLoad[worker_ID];
    #if USE_DOUBLE
      double num = 10;
    #else
      float num = 10;
    #endif
    
    for (int iter = 0; iter < niter; iter++) {
      #if USE_DOUBLE
        num = exp(num) / (1 + exp(num));
      #else
        num = expf(num) / (1 + expf(num));
      #endif
    }
    
    deadline_i += period_i;
    
// uncommented
/*
SerialUSB.print(worker_ID);
    SerialUSB.print(" ");
    SerialUSB.print(deadline_i);
    SerialUSB.print(" ");
    SerialUSB.println(chVTGetSystemTimeX());
*/
    

    lastBeginTime_i = beginTime_i;
    threadCycle_ms[worker_ID] = TIME_I2MS(chVTGetSystemTimeX() - beginTime_i);
    if (deadline_i > chVTGetSystemTimeX()) {
      chThdSleepUntil(deadline_i);
    }
  }
}

//------------------------------------------------------------------------------
// Continue setup() after chBegin() and create the two threads
//------------------------------------------------------------------------------
void chSetup() 
{
  // Here we assume that CH_CFG_ST_TIMEDELTA is set to zero
  // All SAMD-based boards are only supported in “tick mode”
  
  // Check first if ChibiOS configuration is compatible
  // with a non-cooperative scheme checking the value of CH_CFG_TIME_QUANTUM
  if (CH_CFG_TIME_QUANTUM == 0) {
    SerialUSB.println("You must set CH_CFG_TIME_QUANTUM to a non-zero value in");
    #if defined(__arm__)
        SerialUSB.print("src/<board type>/chconfig<board>.h");
    #elif defined(__AVR__)
        SerialUSB.print("src/avr/chconfig_avr.h"); 
    #endif 
    SerialUSB.println(" to enable round-robin scheduling.");
    while (true) {}
  } 
  SerialUSB.print("CH_CFG_TIME_QUANTUM: ");
  SerialUSB.println(CH_CFG_TIME_QUANTUM);

  // Check we do not spawn the idle thread
  if (CH_CFG_NO_IDLE_THREAD == FALSE) {
    SerialUSB.println("You must set CH_CFG_NO_IDLE_THREAD to TRUE");
  }

  
  // Start top thread
  sysLoad.threadLoad[0].thd = chThdCreateStatic(waTop, sizeof(waTop),
    NORMALPRIO + 2, top, (void *)threadPeriod_ms[0]);

  // Start working threads.
  sysLoad.threadLoad[1].thd = chThdCreateStatic(waWorker1, sizeof(waWorker1),
    NORMALPRIO + 1, worker, (void *)1);
  
  sysLoad.threadLoad[2].thd = chThdCreateStatic(waWorker2, sizeof(waWorker2),
    NORMALPRIO + 1, worker, (void *)2);

  sysLoad.threadLoad[3].thd = chThdCreateStatic(waWorker3, sizeof(waWorker3),
    NORMALPRIO + 1, worker, (void *)3);

  // This thread ID
  sysLoad.threadLoad[4].thd = chThdGetSelfX();
}

//------------------------------------------------------------------------------
// setup() function
//------------------------------------------------------------------------------
void setup() 
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  
  SerialUSB.begin(115200);
  while(!SerialUSB) { ; }
  
  if (!CH_DBG_THREADS_PROFILING) {
      SerialUSB.println("You must set CH_DBG_THREADS_PROFILING to TRUE in");
      SerialUSB.print("src/rt/templates/chconf.h ");
      while (true) {}
  } 
  if (!CH_CFG_NO_IDLE_THREAD) {
      SerialUSB.println("You must set CH_CFG_NO_IDLE_THREAD to TRUE in");
      SerialUSB.print("src/rt/templates/chconf.h ");
      while (true) {}
  } 

  SerialUSB.println("Hit any key + ENTER to start ...");
  while(!SerialUSB.available()) { delay(10); }
  
  // Initialize OS and then call chSetup.
  // chBegin() never returns. Loop() is invoked directly from chBegin()
  chBegin(chSetup);
}

//------------------------------------------------------------------------------
// loop() function. It is considered here as the idle thread
//------------------------------------------------------------------------------
void loop() { }

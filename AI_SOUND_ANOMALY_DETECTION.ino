/* =============
    Copyright (c) 2025, STMicroelectronics

    All rights reserved.

    Redistribution and use in source and binary forms, with or without modification, are permitted provided that
    the following conditions are met:

    * Redistributions of source code must retain the above copyright notice, this list of conditions and the
      following disclaimer.

    * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
      following disclaimer in the documentation and/or other materials provided with the distribution.

    * Neither the name of the copyright holders nor the names of its contributors may be used to endorse or promote
      products derived from this software without specific prior written permission.

    *THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
    INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
    DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER / OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
    SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
    SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
    WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
    USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.*
*/
/**
  **************************************************************************
  * Demo: NanoEdge AI process to include in main program body
  *
  * @note  This program must be completed and customized by the user
  **************************************************************************
**/
#include "ArduinoGraphics.h"
#include <Arduino_LED_Matrix.h>

#include "NanoEdgeAI.h"
#define SENSOR_SAMPLES 1024  //buffer size
#define AXIS 1               //microphone is 1 axis
#define DOWNSAMPLE 7        //microphone as a very high data rate, we downsample it
/* Number of samples for learning: set by user ---------------------------------*/
#define LEARNING_ITERATIONS 20
float input_user_buffer[SENSOR_SAMPLES * AXIS];  // Buffer of input values
uint8_t similarity = 0;

int const AMP_PIN = A0;  // Preamp output pin connected to A0


ArduinoLEDMatrix matrix;

/*
 * @brief Collect data process
 *
 * This function is defined by user, depends on applications and sensors
 *
 * @param sample_buffer: [in, out] buffer of sample values
 * @retval None
 * @note   If AXIS_NUMBER = 3 (cf NanoEdgeAI.h), the buffer must be
 *         ordered as follow:
 *         [x0 y0 z0 x1 y1 z1 ... xn yn zn], where xi, yi and zi
 *         are the values for x, y and z axes, n is equal to
 *         DATA_INPUT_USER (cf NanoEdgeAI.h)
 */
void fill_buffer(float sample_buffer[]) {
  /* USER BEGIN */
  static uint16_t temp = 0;      //stock values
  int sub = 0;                   //increment to downsample
  static uint16_t neai_ptr = 0;  //pointers to fill for sound buffer
  //while the buffer is not full
  while (neai_ptr < SENSOR_SAMPLES) {
    //we only get a value every DOWNSAMPLE (32 in this case)
    if (sub > DOWNSAMPLE) {
      /* Fill neai buffer with new accel data */
      sample_buffer[neai_ptr] = analogRead(AMP_PIN);
      /* Increment neai pointer */
      neai_ptr++;
      sub = 0;  //reset increment
    } else {
      //we read the sample even if we don't use it
      //else it is instantaneous and we don't downsample
      temp = analogRead(AMP_PIN);
    }
    sub++;
  }
  neai_ptr = 0;  //reset the beginning position
  /* USER END */
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  delay(500);

  matrix.begin();
  matrix.beginDraw();
  matrix.stroke(0xFFFFFFFF);
  // add some static text
  // will only show "UNO" (not enough space on the display)
  const char text[] = "AI ";
  matrix.textFont(Font_4x6);
  matrix.beginText(0, 1, 0xFFFFFF);
  matrix.println(text);
  matrix.endText();

  /* Initialization ------------------------------------------------------------*/
  enum neai_state error_code = neai_anomalydetection_init(false);

  if (error_code != NEAI_OK) {
    /* This happens if the library works into a not supported board. */
  }

  /* Learning process ----------------------------------------------------------*/
  for (uint16_t iteration = 0; iteration < LEARNING_ITERATIONS; iteration++) {
    Serial.print("setup learning iteration -> ");
    Serial.println(iteration);
    matrix.textFont(Font_4x6);
    matrix.beginText(0, 1, 0xFFFFFF);
    matrix.print("L");
    matrix.println(iteration);
    matrix.endText();

    fill_buffer(input_user_buffer);
    neai_anomalydetection_learn(input_user_buffer);
    delay(300);
  }
  Serial.println("setup learning end");
}

void loop() {
  // put your main code here, to run repeatedly:
  fill_buffer(input_user_buffer);
  neai_anomalydetection_detect(input_user_buffer, &similarity);
  /* USER BEGIN */
  /*
  * e.g.: Trigger functions depending on similarity
  * (blink LED, ring alarm, etc.).
  */
  Serial.print("similarity -> ");
  Serial.println(similarity);

  matrix.textFont(Font_4x6);
  matrix.beginText(0, 1, 0xFFFFFF);
  // matrix.print("S");
   if (similarity < 100) {
     matrix.print(" ");
     if (similarity < 10) {
     matrix.print(" ");
   }
   }
  matrix.println(similarity);
  matrix.endText();

  delay(500);
}
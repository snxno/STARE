# -*- coding: utf-8 -*-
"""
 
V1 - working with "Stepper_Encoder_repeatability_check_V1.ino" aka "Encoder_cyclic_check_V1_02May24" for 45 and 90 deg
V2 - successfully debug logging content, expand the number of cycles to +/- 180 deg, forward and backward 3 cycles
V3 - graphing attempt - successful with absolute and error plots, with "Stepper_Encoder_repeatability_check_V1.ino" aka "Encoder_cyclic_check_V1_02May24"
 
"""
 
import dash
from dash import dcc
from dash import html
import plotly.express as px
import plotly.graph_objs as go
import pandas as pd
import numpy as np
import smbus2 as smbus
import struct
import time
import math
from skspatial.objects import Plane, Point, Vector
import base64
import io
from dash import dash_table
import subprocess
from datetime import datetime
 
# device address
ESP32_IOT = 0x05
 
# initialize serial commumication
bus = smbus.SMBus(1)
time.sleep(1)
 
gear_reduction = [1, 1, 1, 1, 1, 1] #-ve sign to flip direction of physical motor
steps_per_rotation = [200, 200, 200, 200, 200, 200]
micro_steps = [16, 16, 16, 16, 16, 16]
 
data = []
column_headers = ['Cycle',
                    'Rows',
                  'Tgt Angle',
                  'Encoder 1', 'Encoder 2', 'Encoder 3', 'Encoder 4', 'Encoder 5', 'Encoder 6',
                  ]
 
csv_data = []
 
def writeNumbers(values):
    # sending an float to the arduino
    # consider changing d to f for float precision
    byteList = []
    for value in values:
        value = int(value)
        byteList += list(struct.pack('i', value))
    #print(byteList)
    byteList.append(0)  # fails to send last byte over I2C, hence this needs to be added 
    try:
        bus.write_i2c_block_data(ESP32_IOT, byteList[0], byteList[1:len(byteList)])#[0:11]) byteList[0], 
    except IOError:
        subprocess.call(['i2cdetect', '-y', '1'])
    time.sleep(1)
     
     
     
     
app = dash.Dash(__name__, suppress_callback_exceptions=True, title='ESP32 Stepper Encoder Cycling')
 
 
app.layout = html.Div([
     
    #dcc.Store(id='memory_output'),
 
    html.Div([   
         
    html.Div([   
         
        html.Div([
             
            html.Div([   
                html.Img(src=app.get_asset_url('Jason_H_Engineering_Logo_100_100_V1.png')),
            ], className='one columns'),
             
            html.Br(),
        ], className='row'),       
    
    ], className='three columns'),
 
    ], className='row'),
 
    html.Div([
        html.Button('Run', id='btn-1',style={'width': '280px'}),
    ], className='row'),     
 
 
 
 
    html.Div([
         
         
 
    html.Br(),            
 
         
    # html.Div([
    #     html.H4("Plot (Angle cycles)")
    # ]),   
    #html.Div([
    dcc.Loading(
        id="loading_1",
        children=[html.Div([dcc.Graph(id='go_graph_1')], className='six columns')],
        type="circle",
    ),
    #], className='six columns'),
 
 
    # html.Div([
    #     html.H4("Plot (Error)")
    # ]),   
     
    #html.Div([
    dcc.Loading(
        id="loading_2",
        children=[html.Div([dcc.Graph(id='go_graph_2')], className='six columns')],
        type="circle",
    ),   
    #], className='six columns'),
     
    ], className='row'),
     
 
    html.Div([
         html.Div(id="encoder_position_table"),
          ], className='row'),
     
 
 
    # html.Div([
         
    # html.Div([
         
    # html.Button('Run', id='btn-1',style={'width': '280px'}),
 
    # html.Br(),            
    # html.Div([
    #      html.Div(id="encoder_position_table"),
    #       ], className='row'),
     
     
    # ], className='four columns'),
     
    # html.Div([
         
    # # html.Div([
    # #     html.H4("Plot (Angle cycles)")
    # # ]),   
      
    # dcc.Loading(
    #     id="loading_1",
    #     children=[html.Div([dcc.Graph(id='go_graph_1')], className='row')],
    #     type="circle",
    # ),
 
 
    # # html.Div([
    # #     html.H4("Plot (Error)")
    # # ]),   
      
    # dcc.Loading(
    #     id="loading_2",
    #     children=[html.Div([dcc.Graph(id='go_graph_2')], className='row')],
    #     type="circle",
    # ),
 
        
    # ], className='eight columns'),
    # ], className='row'),
 
 
    ]) 
 
 
 
# 3d chart handler for angles input (forward kinematics)
@app.callback(
    dash.dependencies.Output('go_graph_1', 'figure'),
    dash.dependencies.Output('go_graph_2', 'figure'),
    dash.dependencies.Output('encoder_position_table', 'children'),
    [
    dash.dependencies.Input('btn-1', 'n_clicks')
    ])
def update_table(btn1):
     
    # method to check if button click, so that fig update only upon click
    # https://stackoverflow.com/questions/62671226/plotly-dash-how-to-reset-the-n-clicks-attribute-of-a-dash-html-button
    changed_id = [p['prop_id'] for p in dash.callback_context.triggered][0]
     
    start_angle = [0]*6
    steps_array = [0]*6
     
    if 'btn-1' in changed_id:
         
        csv_data = []
        now = datetime.now()
        dt_string = now.strftime("D"+"%d%m%Y"+"_T"+"%H%M%S")
        csv_name = r'Encoder_logger_'+dt_string+'.csv'
             
        # if 1 round is forward and back
        activation_angle = 45
        number_of_activation = int(180/activation_angle)+1
         
        polarity = [1,-1]
         
        cycles = 3
        count = 0
         
        for m in range(cycles):
         
            for k in polarity:
             
                for j in range(number_of_activation):
                     
                    count = count+1
                 
                    for i in range(len(start_angle)):
                        steps_array[i] = round(((start_angle[i] + (activation_angle*j*k)) * gear_reduction[i] * micro_steps[i] / (360/steps_per_rotation[i])),0)
                     
                    print(steps_array)
                    writeNumbers(steps_array)
                     
                    time.sleep(1)
                                     
                    data = []
                    the_struct = [0, 0, 0, 0, 0, 0, 0] # first 6 for 6 motors, int calibration status,  
                     
                    # test reference from https://stackoverflow.com/questions/40196733/how-to-pass-arduino-struct-to-raspberry-pi-via-i2c
                    #while initialization_flag == 0:
                    try:
                        data=bus.read_i2c_block_data(ESP32_IOT,0x00,28) #read_i2c_block_data(i2c_addr, register, length, force=None)
                        # print("recieve from slave:")
                        # print(data)
                         
                        byte_data = bytearray(data) # have to convert to array of bytes
                        # print(byte_data)
                        the_struct = struct.unpack('iiiiiii', byte_data)
                        # print("unpacked as:")
                        # print(the_struct)
                        # print(type(the_struct))        
                         
                        #newdict = dict(the_struct)
                        encoder_df = pd.DataFrame([the_struct])
                        encoder_df = encoder_df[encoder_df.columns[:-1]] #remove last column
                        #encoder_df = encoder_df/100
                        encoder_df = ((encoder_df + 18000) % 36000 - 18000) /100
                        # print("encoder_df")
                        # print(encoder_df)
                         
                        if (activation_angle*j*k == 180):
                            for column_number in range(6):
                                if encoder_df[column_number][0] < 0:
                                    encoder_df[column_number][0] = 360 + encoder_df[column_number][0]
                             
                        if (activation_angle*j*k == -180):
                            for column_number in range(6):
                                if encoder_df[column_number][0] > 0:
                                    encoder_df[column_number][0] = encoder_df[column_number][0] - 360                          
                         
                        # encoder_df_to_dict = encoder_df.to_dict("records")
                        # print("encoder_df_to_dict")
                        # print(encoder_df_to_dict)
                         
                        # column_headers = ['Cycle',
                        #                     'Rows',
                        #                   'Tgt Angle',
                        #                   'Encoder 1', 'Encoder 2', 'Encoder 3', 'Encoder 4', 'Encoder 5', 'Encoder 6',
                        #                   ]
                         
                 
                        receive_data = True
         
                        row = [
                            m+1,
                            count,
                            activation_angle*j*k,
                            encoder_df[0][0],
                            encoder_df[1][0],
                            encoder_df[2][0],
                            encoder_df[3][0],
                            encoder_df[4][0],
                            encoder_df[5][0]
                            ]
         
                        csv_data.append(row)
                         
         
                    except IOError:
                        print("remote i/o error")
                        subprocess.call(['i2cdetect', '-y', '1'])
                        time.sleep(1)    
                     
                    df = pd.DataFrame(csv_data, columns = column_headers)
                     
                    df["Err. 1"] = round(df["Encoder 1"] - df["Tgt Angle"],2)
                    df["Err. 2"] = round(df["Encoder 2"] - df["Tgt Angle"],2)
                    df["Err. 3"] = round(df["Encoder 3"] - df["Tgt Angle"],2)
                    df["Err. 4"] = round(df["Encoder 4"] - df["Tgt Angle"],2)
                    df["Err. 5"] = round(df["Encoder 5"] - df["Tgt Angle"],2)
                    df["Err. 6"] = round(df["Encoder 6"] - df["Tgt Angle"],2)
                     
                    df.to_csv(csv_name, index = False, header = True, mode='w+')
          
         
        if receive_data:
             
            html_string_1 = html.B("Encoder Data")
             
            table = html.Div([
        
                    html.Div([        
                     
                    html.Br(), 
                    html.Div(html_string_1),
                    dash_table.DataTable(
                        id="encoder_table",
                        data=df.to_dict("records"),
                        columns=[{"name": i, "id": i} for i in df.columns],
                        style_table={'height': 'auto', 'overflowY': 'auto', 'overflowX': 'auto'},
                        style_cell={'textAlign': 'left',
                                    'font_size': '13px'},
                        style_data={
                            'whiteSpace': 'normal',
                            'height': 'auto',
                        },
                        fill_width=False
                    ),
                ], className='row'),
                     
                     
                ])
     
        else:
     
            table = None
 
        fig1 = go.Figure()
         
        # fig.add_trace(go.Scatter(x=df["Rows"], y=df["Tgt Angle"],
        #             mode='lines+markers',
        #             name='Tgt Angle'))
 
        for n in range(2,9):
            fig1.add_trace(go.Scatter(x=df["Rows"], y=df[df.columns[n]],
                        mode='lines+markers',
                        name=df.columns[n]))   
             
        fig1.update_layout(
            title="Plot (Angle cycles)",
            xaxis_title="Rows",
            yaxis_title="Angle (°)"
        )
 
 
        fig2 = go.Figure()
         
        # fig.add_trace(go.Scatter(x=df["Rows"], y=df["Tgt Angle"],
        #             mode='lines+markers',
        #             name='Tgt Angle'))
 
        for n in range(9,15):
            fig2.add_trace(go.Scatter(x=df["Rows"], y=df[df.columns[n]],
                        mode='lines+markers',
                        name=df.columns[n]))   
             
        fig2.update_layout(
            title="Plot (Angle error)",
            xaxis_title="Rows",
            yaxis_title="Angle (°)"
        )
 
 
        return fig1, fig2, table
     
 
 
if __name__ == '__main__':
    app.run_server(host= '0.0.0.0',debug=False)
#EVENT TIMESTAMP
builtin_interfaces/Time timestamp  #Time at which the event occurred   #builtin_interfaces/Time is a predefined ROS 2 message type representing a timestamp.

#EVENT IDENTIFICATION
string event_id                     #Unique identifier for this event
string experiment_id                #identifies the experimental run
string request_id                   #Connects events belonging to one perception request
uint64 sequence_number              #Identifying ordering and missing events

#EVENT ORIGIN
string source_node                  #Identifies the publishing node
string event_type                   #Identifies the type of event

#EXECUTION CONTEXT
string execution_mode               #LOCAL, EDGE or N/A
string image_id                     # Identifies the associated image

#MEASUREMENT INFO
string metric_name                  #Name of the measurement
float64 metric_value                #Numerical measurement
string unit                         #ms, bytes, %, etc.

#DESCRPTIVE DATA
string description                   #Additional context
string metric_text                   #string to write in it the color 
# ErgoRecord.msg
# The whole ergonomic state of one person at one skeleton sample, on one fixed topic
# (/arise_ergo/operator/ergo_record), for Orion-LD's DDS Enabler: one message, one
# NGSI-LD attribute, one CrateDB row. Published by record_publisher at every ergo_data
# sample, with the latest scores and alert state of the same body.
# ROS4HRI style: stamp = time of the skeleton sample, frame_id = body_<body_id>.
std_msgs/Header header

ErgoData ergo
RULAScore rula
RebaScore reba
ErgoAlert alert

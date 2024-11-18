import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import Transform, Vector3


class TestDiff(Node):
    def __init__(self):
        super().__init__('test_diff')
        # Dichiarazione delle due posizioni TF
        self.tf_res = Transform()

        self.tf1 = Transform()
        self.tf1.translation.x = 1.0
        self.tf1.translation.y = 1.0
        self.tf1.translation.z = 1.0

        self.tf2 = Transform()
        self.tf2.translation.x = 4.0
        self.tf2.translation.y = 5.0
        self.tf2.translation.z = 6.0

        # Timer per eseguire periodicamente la funzione diff
        self.timer = self.create_timer(1.0, self.tf_to_numpy)  # Chiama diff ogni secondo

    def tf_diff(self, tf1, tf2):
        """
        Sottrae le posizioni (translations) di due oggetti Transform
        e restituisce un oggetto Vector3 contenente la differenza.
        """
        result = Vector3()
        result.x = tf2.translation.x - tf1.translation.x
        result.y = tf2.translation.y - tf1.translation.y
        result.z = tf2.translation.z - tf1.translation.z

        return result
    
    def tf_pos_to_numpy(tf):
        translation = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        rotation = np.array([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w])
        return translation,rotation

def main():
    rclpy.init()

    test_diff_node = TestDiff()  # Ensure you use the correct class name
    rclpy.spin(test_diff_node)

    test_diff_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
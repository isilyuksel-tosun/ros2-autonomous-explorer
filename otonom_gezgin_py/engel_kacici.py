import math
import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class EngelKaciciNode(Node):
    def __init__(self):
        super().__init__('engel_kacici')

        self.declare_parameter('ileri_hiz', 0.22)
        self.declare_parameter('donus_hizi', 0.90)
        self.declare_parameter('guvenli_mesafe', 0.45)

        self.ileri_hiz = self.get_parameter('ileri_hiz').value
        self.donus_hizi = self.get_parameter('donus_hizi').value
        self.guvenli_mesafe = self.get_parameter('guvenli_mesafe').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # Durumlar: DUVAR_ARA -> DUVAR_TAKIP -> KOPRU
        self.durum = 'DUVAR_ARA'
        self.hedef_duvar_mesafesi = 0.42
        self.x = 0.0
        self.y = 0.0
        self.son_x = None
        self.son_y = None
        self.toplam_mesafe = 0.0
        self.duvar_mesafesi_sayaci = 0.0
        self.kopru_adim = 0
        self.log_sayaci = 0

        self.get_logger().info('Sag El Duvar Takibi ve Kopruleme Algoritmasi Baslatildi.')

    def temiz_min(self, dilim):
        gecerli = [r for r in dilim if 0.05 < r < 10.0 and not math.isinf(r)]
        return min(gecerli) if gecerli else 10.0

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        if self.son_x is not None:
            adim = math.hypot(self.x - self.son_x, self.y - self.son_y)
            self.toplam_mesafe += adim
            if self.durum == 'DUVAR_TAKIP':
                self.duvar_mesafesi_sayaci += adim
        self.son_x = self.x
        self.son_y = self.y

    def scan_callback(self, msg: LaserScan):
        if len(msg.ranges) < 360:
            return

        # LiDAR sektörleri: Ön (0°), Ön-Sağ (315°), Tam Sağ (270°)
        on_min = self.temiz_min(list(msg.ranges[0:25]) + list(msg.ranges[335:360]))
        on_sag_min = self.temiz_min(list(msg.ranges[295:335]))
        sag_min = self.temiz_min(list(msg.ranges[250:290]))

        komut = Twist()

        # 1. DUVAR_ARA: Önüne duvar çıkana kadar düz ilerle
        if self.durum == 'DUVAR_ARA':
            if on_min < self.guvenli_mesafe:
                self.durum = 'DUVAR_TAKIP'
                self.duvar_mesafesi_sayaci = 0.0
            else:
                komut.linear.x = self.ileri_hiz
                komut.angular.z = 0.0

        # 2. DUVAR_TAKIP: Sağındaki duvarı sabit mesafede takip ederek tüm odaları gez
        elif self.durum == 'DUVAR_TAKIP':
            # 10 metre duvar takip edildiyse iç bölmelere geçmek için köprüleme başlat
            if self.duvar_mesafesi_sayaci > 10.0:
                self.durum = 'KOPRU'
                self.kopru_adim = random.randint(14, 22)
                self.duvar_mesafesi_sayaci = 0.0
            elif on_min < self.guvenli_mesafe:
                # Önünde duvar veya iç köşe var -> sola dönerek duvarı sağına al
                komut.linear.x = 0.0
                komut.angular.z = self.donus_hizi
            else:
                # Sağ ve ön-sağ mesafesine göre P-kontrol ile duvarı takip et
                referans_mesafe = min(sag_min, on_sag_min)
                hata = self.hedef_duvar_mesafesi - referans_mesafe
                duzeltme = max(-0.55, min(0.55, 1.4 * hata))

                komut.linear.x = self.ileri_hiz * 0.9
                komut.angular.z = duzeltme

        # 3. KOPRU: Duvardan sola doğru ayrılıp arenanın merkezindeki diğer duvarlara geç
        elif self.durum == 'KOPRU':
            if self.kopru_adim > 0:
                komut.linear.x = 0.05
                komut.angular.z = self.donus_hizi
                self.kopru_adim -= 1
            else:
                self.durum = 'DUVAR_ARA'

        self.cmd_pub.publish(komut)

        self.log_sayaci += 1
        if self.log_sayaci % 15 == 0:
            self.get_logger().info(
                f'Durum: {self.durum} | On: {on_min:.2f}m | Sag: {sag_min:.2f}m | '
                f'Konum: ({self.x:.2f}, {self.y:.2f}) | Yol: {self.toplam_mesafe:.2f}m'
            )


def main(args=None):
    rclpy.init(args=args)
    node = EngelKaciciNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

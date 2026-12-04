"""Terminalden sohbet arayuzu: kullanicinin dogal dil komutunu local bir
LLM'e (Ollama uzerinden) sorar, modelin urettigi JSON'u ayiklayip
/rover/command topic'ine yayinlar. motion_controller.cpp bu topic'i
zaten dinliyor, dolayisiyla bu dugum yalnizca "ceviri" isini yapiyor.

Calistirmadan once: Ollama'nin kurulu ve `ollama serve` ile ayakta
olmasi, istenen modelin de `ollama pull <model>` ile cekilmis olmasi
gerekir (ornek: `ollama pull llama3.1`).
"""

import json
import threading
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from rover_llm_bridge.world_knowledge import describe_objects_for_prompt

# Ollama'nin varsayilan yerel sunucu adresi. Baska bir local LLM sunucusu
# kullanmak istersen (orn. LM Studio) bu URL'i ve asagidaki istek/cevap
# formatini ona gore degistirmen yeterli; node'un geri kalani aynen kalir.
OLLAMA_CHAT_URL = "http://localhost:11434/api/chat"

# Modele "kimligini" ve uyacagi kurallari anlatan sabit talimat. Her sohbet
# mesajinda ayni sistem mesaji gonderilir, boylece model baglami unutmaz.
SYSTEM_PROMPT = f"""Sen bir mobil robotu yoneten bir komut cevirmenisin.
Kullanici sana dogal dilde (Turkce veya Ingilizce) bir komut verecek.
Senin gorevin bu komutu, robotun anlayacagi TEK bir JSON nesnesine cevirmek.

Yalnizca asagidaki 4 komut turunden birini uretebilirsin:
1. Duz git:      {{"cmd": "move", "distance": <metre, float, negatifse geri gider>}}
2. Don:          {{"cmd": "turn", "angle": <derece, float, pozitif=sola, negatif=saga>}}
3. Noktaya git:  {{"cmd": "go_to", "x": <float>, "y": <float>}}
4. Dur:          {{"cmd": "stop"}}

Haritadaki bilinen nesneler ve koordinatlari:
{describe_objects_for_prompt()}

Kullanici bu nesnelerden birine gitmeni isterse "go_to" komutunu o nesnenin
x,y koordinatlariyla uret. Koordinati tahmin etme, sadece yukarida verilenleri
kullan. Listede olmayan bir nesne istenirse veya komut belirsizse:
{{"cmd": "stop"}}
uret.

COK ONEMLI KURALLAR:
- Cevabin SADECE gecerli bir JSON nesnesi olacak.
- Aciklama, selamlama, markdown kod blogu (```) KULLANMA. Sadece JSON yaz.
"""


def extract_json(text: str) -> dict:
    """Modelin cevabindan ilk gecerli JSON nesnesini ayiklar.

    Kucuk/yerel modeller bazen JSON'un etrafina istemeden bosluk veya tek
    satirlik aciklama ekleyebiliyor; bu yuzden metindeki ilk '{' ile son '}'
    arasini alip onu ayristiriyoruz.
    """
    start = text.find("{")
    end = text.rfind("}")
    if start == -1 or end == -1 or end < start:
        raise ValueError(f"Cevapta JSON bulunamadi: {text!r}")
    return json.loads(text[start:end + 1])


class LlmChatNode(Node):
    def __init__(self):
        super().__init__("llm_chat_node")

        # ROS2 parametresi: calistirirken --ros-args -p model:=<isim> ile
        # farkli bir Ollama modeli secebilirsin.
        self.declare_parameter("model", "llama3.1")
        self.model_name = self.get_parameter("model").get_parameter_value().string_value

        self.command_pub = self.create_publisher(String, "/rover/command", 10)
        self.status_sub = self.create_subscription(
            String, "/rover/status", self.on_status, 10
        )

        self.get_logger().info(
            f"LLM sohbet koprusu basladi. Model: {self.model_name}"
        )

    def on_status(self, msg: String):
        """motion_controller.cpp'den gelen durum bildirimini terminale yazar."""
        print(f"[ROBOT] {msg.data}")

    def ask_llm(self, user_text: str) -> dict:
        """Kullanicinin mesajini Ollama'ya gonderir, JSON komutu dondurur."""
        payload = {
            "model": self.model_name,
            "stream": False,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_text},
            ],
        }
        request = urllib.request.Request(
            OLLAMA_CHAT_URL,
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(request, timeout=60) as response:
            body = json.loads(response.read().decode("utf-8"))

        reply_text = body["message"]["content"]
        return extract_json(reply_text)

    def send_command(self, command: dict):
        """Ayiklanan JSON komutunu /rover/command topic'ine yayinlar."""
        msg = String()
        msg.data = json.dumps(command)
        self.command_pub.publish(msg)
        print(f"[SEN -> ROBOT] {msg.data}")


def chat_loop(node: LlmChatNode):
    print("Robotla sohbet etmeye basla. Cikmak icin 'exit' yaz.\n")
    while rclpy.ok():
        try:
            user_text = input("Sen: ").strip()
        except EOFError:
            break

        if not user_text:
            continue
        if user_text.lower() in ("exit", "quit", "cik", "çık"):
            break

        try:
            command = node.ask_llm(user_text)
        except urllib.error.URLError:
            print("[HATA] Ollama'ya baglanilamadi. 'ollama serve' calisiyor mu?")
            continue
        except (ValueError, KeyError, json.JSONDecodeError) as exc:
            print(f"[HATA] Model cevabi anlasilamadi: {exc}")
            continue

        node.send_command(command)


def main():
    rclpy.init()
    node = LlmChatNode()

    # rclpy.spin() bloklayici bir dongu; terminalden input() da bloklayici.
    # Ikisini ayni thread'de calistiramayiz. Bu yuzden ROS tarafini
    # (status mesajlarini dinlemeyi) arka plan thread'ine atiyoruz, ana
    # thread'i de kullanicinin yazdiklarini okumaya ayiriyoruz.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        chat_loop(node)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()

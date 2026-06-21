#include <chrono>
#include <string>
#include <memory>
#include <cstdio>
#include <cctype>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class CommandMultiplexer : public rclcpp::Node
{
public:
    CommandMultiplexer() : Node("command_multiplexer_node")
    {
        current_mode = 'M';
        current_rpm_base = 1000; // Valor padrão seguro para não ficar parado sempre

        last_manual_cmd = "X";
        last_tracking_ajuste = "0 0"; // Recebe "ajuste_esq ajuste_dir"

        stm32_pub = this->create_publisher<std_msgs::msg::String>("/command/move", 10);

        ihm_sub = this->create_subscription<std_msgs::msg::String>(
            "/ihm/set_mode", 10, std::bind(&CommandMultiplexer::ihm_callback, this, std::placeholders::_1));

        manual_sub = this->create_subscription<std_msgs::msg::String>(
            "/pilot/manual_cmd", 10, std::bind(&CommandMultiplexer::manual_callback, this, std::placeholders::_1));

        tracking_sub = this->create_subscription<std_msgs::msg::String>(
            "/pilot/tracking_cmd", 10, std::bind(&CommandMultiplexer::tracking_callback, this, std::placeholders::_1));

        timer = this->create_wall_timer(100ms, std::bind(&CommandMultiplexer::timer_heartbeat_callback, this));

        RCLCPP_INFO(this->get_logger(), "Multiplexer corrigido e pronto.");
    }

private:
    void ihm_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        char mode_lido;
        int rpm_lido = current_rpm_base; // Mantém o anterior se não vier novo

        // sscanf com tratamento flexível: lê o modo e opcionalmente o RPM
        int lidos = sscanf(msg->data.c_str(), "%c %d", &mode_lido, &rpm_lido);

        if (lidos >= 1) // Se leu pelo menos o modo
        {
            current_mode = toupper(mode_lido);
            if (lidos == 2)
                current_rpm_base = rpm_lido;
            RCLCPP_INFO(this->get_logger(), "Modo: %c, Base: %d", current_mode, current_rpm_base);
        }
    }

    void manual_callback(const std_msgs::msg::String::SharedPtr msg) { last_manual_cmd = msg->data; }
    void tracking_callback(const std_msgs::msg::String::SharedPtr msg) { last_tracking_ajuste = msg->data; }

    void timer_heartbeat_callback()
    {
        std_msgs::msg::String out_msg;
        char buffer[64];

        if (current_mode == 'M')
        {
            int vel_esq = 0, vel_dir = 0;
            char cmd = last_manual_cmd.empty() ? 'X' : toupper(last_manual_cmd[0]);

            if (cmd == 'W')
            {
                vel_esq = current_rpm_base;
                vel_dir = current_rpm_base;
            }
            else if (cmd == 'S')
            {
                vel_esq = -current_rpm_base;
                vel_dir = -current_rpm_base;
            }
            else if (cmd == 'A')
            {
                vel_esq = -current_rpm_base;
                vel_dir = current_rpm_base;
            }
            else if (cmd == 'D')
            {
                vel_esq = current_rpm_base;
                vel_dir = -current_rpm_base;
            }
            else if (cmd == 'P')
            {
                vel_esq = 0;
                vel_dir = 0;
            }

            sprintf(buffer, "M %d %d", vel_esq, vel_dir);
            out_msg.data = buffer;
        }
        else if (current_mode == 'T')
        {
            int adj_esq = 0, adj_dir = 0;
            sscanf(last_tracking_ajuste.c_str(), "%d %d", &adj_esq, &adj_dir);

            int vel_esq;
            int vel_dir;
            // A lógica de controle: Base + Correção da Câmera
            if (adj_esq != 0 && adj_dir != 0)
            {
                vel_esq = current_rpm_base + adj_esq;
                vel_dir = current_rpm_base + adj_dir;
            }
            else
            {
                vel_esq = 0;
                vel_dir = 0;
            }
            sprintf(buffer, "T %d %d", vel_esq, vel_dir);
            out_msg.data = buffer;
        }
        else if (current_mode == 'A')
        {
            sprintf(buffer, "A %d %d", current_rpm_base, current_rpm_base);
            out_msg.data = buffer;
        }
        else
        {
            // Modo desconhecido ou falha, por segurança para tudo
            out_msg.data = "X 0 0";
        }

        stm32_pub->publish(out_msg);
    }

    char current_mode;
    int current_rpm_base;
    std::string last_manual_cmd;
    std::string last_tracking_ajuste;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stm32_pub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ihm_sub, manual_sub, tracking_sub;
    rclcpp::TimerBase::SharedPtr timer;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CommandMultiplexer>());
    rclcpp::shutdown();
    return 0;
}
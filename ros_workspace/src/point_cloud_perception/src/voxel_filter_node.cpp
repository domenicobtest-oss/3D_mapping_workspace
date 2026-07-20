// --- LIBRERIE ROS2 ---
#include <rclcpp/rclcpp.hpp>                        // Libreria principale per i nodi ROS2
#include <sensor_msgs/msg/point_cloud2.hpp>         // Tipo di messaggio ROS2 per le nuvole di punti 3D

// --- LIBRERIE DI CONVERSIONE ROS2 <-> PCL ---
#include <pcl_conversions/pcl_conversions.h>        // Permette di convertire i messaggi ROS2 in oggetti PCL e viceversa

// --- LIBRERIE PCL (Point Cloud Library) ---
#include <pcl/filters/voxel_grid.h>                 // Contiene l'algoritmo di filtraggio Voxel Grid
#include <pcl/io/pcd_io.h>                          // Contiene le classi PCDReader e PCDWriter per salvare/leggere file .pcd

// --- LIBRERIE STANDARD C++ ---
#include <chrono>                                   // Per misurare i tempi di calcolo della CPU al millisecondo
#include <string>                                   // Per la gestione delle stringhe (percorsi dei file)

class VoxelFilterNode : public rclcpp::Node
{
public:
    VoxelFilterNode() : Node("voxel_filter_node")
    {
        // Sottoscrizione al topic nativo della telecamera in Gazebo
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/points", 10, 
            std::bind(&VoxelFilterNode::cloud_callback, this, std::placeholders::_1));

        // Pubblicazione della nuvola ottimizzata
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/camera/points_filtered", 10);
        
        // Percorso assoluto della cartella di salvataggio dei file .pcd
        path_ = "/root/ros_workspace/src/point_cloud_perception/point_clouds/";
        
        RCLCPP_INFO(this->get_logger(), "--> Nodo [Voxel Filter] avviato correttamente e in ascolto.");
    }

private:
    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // CONTROLLO DI SICUREZZA: Se la nuvola è vuota, evita di elaborarla per non generare segmentation fault
        if (msg->data.empty() || msg->width == 0) {
            RCLCPP_WARN(this->get_logger(), "Ricevuta nuvola di punti vuota. Salto il frame.");
            return;
        }

        // 1. Converti il messaggio ROS2 nel formato contenitore nativo di PCL (PCLPointCloud2)
        pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2());
        pcl_conversions::toPCL(*msg, *cloud);

        // Calcola quanti punti ci sono all'inizio
        long punti_originali = cloud->width * cloud->height;

        // Istanziamo il writer specifico per gestire gli oggetti PCLPointCloud2
        pcl::PCDWriter writer;

        // CORREZIONE ERRORE: Salvataggio della Nuvola Grezza Originale in formato binario
        writer.writeBinary(path_ + "cloud.pcd", *cloud);

        // --- INIZIO MISURAZIONE TEMPO DI COMPUTAZIONE Voxel ---
        auto start_time = std::chrono::high_resolution_clock::now();

        // 2. Configurazione ed esecuzione del filtro Voxel Grid
        pcl::PCLPointCloud2::Ptr voxel_cloud(new pcl::PCLPointCloud2());
        pcl::VoxelGrid<pcl::PCLPointCloud2> voxel_filter;
        voxel_filter.setInputCloud(cloud);
        voxel_filter.setLeafSize(0.05, 0.05, 0.05); // Dimensione del cubo: 5cm x 5cm x 5cm
        voxel_filter.filter(*voxel_cloud);

        // --- FINE MISURAZIONE TEMPO Voxel ---
        auto end_time = std::chrono::high_resolution_clock::now();
        
        // Calcolo del tempo CPU impiegato (in millisecondi con precisione decimale)
        double tempo_cpu_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count() / 1000.0;

        // Calcolo delle statistiche di riduzione dati
        long punti_filtrati = voxel_cloud->width * voxel_cloud->height;
        double percentuale_riduzione = (1.0 - ((double)punti_filtrati / punti_originali)) * 100.0;

        // STAMPA DELLE METRICHE NEL TERMINALE
        RCLCPP_INFO(this->get_logger(), 
                    "[METRICA VOXEL] Input: %ld pt | Output: %ld pt | Riduzione Carico: %.2f%% | Tempo CPU: %.3f ms", 
                    punti_originali, punti_filtrati, percentuale_riduzione, tempo_cpu_ms);

        // CORREZIONE ERRORE: Salvataggio della Nuvola Voxelizzata in formato binario
        writer.writeBinary(path_ + "voxelized.pcd", *voxel_cloud);

        // 3. Riconversione in messaggio ROS2 per la pubblicazione
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl_conversions::fromPCL(*voxel_cloud, output_msg);
        
        // CRUCIALE: Mantiene lo stesso timestamp e frame_id (es. camera_link) per non rompere i calcoli TF dello SLAM
        output_msg.header = msg->header; 
        
        publisher_->publish(output_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    std::string path_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VoxelFilterNode>());
    rclcpp::shutdown();
    return 0;
}
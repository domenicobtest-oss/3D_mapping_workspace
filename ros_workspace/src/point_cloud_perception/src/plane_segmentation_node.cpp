// --- LIBRERIE ROS2 ---
#include <rclcpp/rclcpp.hpp>                        // Libreria principale per i nodi ROS2
#include <sensor_msgs/msg/point_cloud2.hpp>         // Tipo di messaggio ROS2 per le nuvole di punti 3D

// --- LIBRERIE DI CONVERSIONE ROS2 <-> PCL ---
#include <pcl_conversions/pcl_conversions.h>        // Permette le conversioni PointCloud2 <-> pcl::PointCloud

// --- LIBRERIE PCL (Point Cloud Library) ---
#include <pcl/point_types.h>                        // Definisce il tipo di punto geometrico usato (pcl::PointXYZ)
#include <pcl/sample_consensus/method_types.h>      // Tipi di campionamento matematico per il consenso (es. SAC_RANSAC)
#include <pcl/sample_consensus/model_types.h>       // Modelli geometrici da cercare (es. SACMODEL_PLANE per i piani)
#include <pcl/segmentation/sac_segmentation.h>      // Contiene l'algoritmo di segmentazione core RANSAC
#include <pcl/filters/extract_indices.h>            // Permette di estrarre o rimuovere punti usando indici geometrici
#include <pcl/io/pcd_io.h>                          // Permette la scrittura binaria dei file .pcd

// --- LIBRERIE STANDARD C++ ---
#include <chrono>                                   // Per misurare i tempi di calcolo della CPU al millisecondo
#include <string>                                   // Per la gestione delle stringhe dei percorsi

class PlaneSegmentationNode : public rclcpp::Node
{
public:
    PlaneSegmentationNode() : Node("plane_segmentation_node")
    {
        // Sottoscrizione al topic in uscita dal PRIMO nodo (Voxel)
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/points_filtered", 10,
            std::bind(&PlaneSegmentationNode::cloud_callback, this, std::placeholders::_1));

        // Pubblicazione del flusso definitivo (senza pavimento) destinato a RTAB-Map
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/camera/points_no_floor", 10);

        path_ = "/root/ros_workspace/src/point_cloud_perception/point_clouds/";
        
        RCLCPP_INFO(this->get_logger(), "--> Nodo [Plane Segmentation] avviato correttamente e in ascolto.");
    }

private:
    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // CONTROLLO DI SICUREZZA
        if (msg->data.empty() || msg->width == 0) {
            return;
        }

        // 1. Converti il messaggio ROS2 in una PointCloud PCL basata su punti cartesiani standard XYZ
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        long punti_ingresso = cloud->size();
        
        // Contenitori PCL per i risultati del RANSAC
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane_seg_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

        // --- INIZIO MISURAZIONE TEMPO CRITICO RANSAC ---
        auto start_time = std::chrono::high_resolution_clock::now();

        // 2. Configurazione dell'algoritmo RANSAC per l'individuazione del piano
        pcl::SACSegmentation<pcl::PointXYZ> plane_seg;
        plane_seg.setOptimizeCoefficients(true);       // Ottimizza i coefficienti matematici del piano (Ax + By + Cz + D = 0)
        plane_seg.setModelType(pcl::SACMODEL_PLANE);    // Specifica che cerchiamo un PIANO geometrico
        plane_seg.setMethodType(pcl::SAC_RANSAC);       // Specifica l'uso del metodo RANSAC
        plane_seg.setDistanceThreshold(0.02);           // Tolleranza: i punti entro 2cm dal piano ideale fanno parte del pavimento
        plane_seg.setInputCloud(cloud);
        plane_seg.segment(*inliers, *coefficients);     // Esegue la segmentazione matematica

        // CONTROLLO DI SICUREZZA: Se l'algoritmo non trova nessun piano valido (es. robot inclinato o che guarda il vuoto)
        if (inliers->indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "Impossibile rilevare un piano geometrico coerente in questo frame.");
            return;
        }

        // 3. Estrazione indici: Rimuoviamo il piano trovato tenendo tutto il resto
        pcl::ExtractIndices<pcl::PointXYZ> extract_indices;
        extract_indices.setInputCloud(cloud);
        extract_indices.setIndices(inliers);
        extract_indices.setNegative(true);              // TRUE significa: Cancella gli inliers (pavimento) e tieni gli ostacoli
        extract_indices.filter(*plane_seg_cloud);

        // --- FINE MISURAZIONE TEMPO RANSAC ---
        auto end_time = std::chrono::high_resolution_clock::now();
        
        double tempo_cpu_ms = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count() / 1000.0;

        // Raccolta dati statistici per la relazione
        long punti_pavimento = inliers->indices.size();
        long punti_ostacoli = plane_seg_cloud->size();
        double percentuale_pavimento = ((double)punti_pavimento / punti_ingresso) * 100.0;

        // STAMPA DELLE METRICHE NEL TERMINALE
        RCLCPP_INFO(this->get_logger(), 
                    "[METRICA RANSAC] In: %ld pt | Pavimento rimosso: %ld (%.1f%%) | Ostacoli rimasti: %ld | Tempo CPU: %.3f ms", 
                    punti_ingresso, punti_pavimento, percentuale_pavimento, punti_ostacoli, tempo_cpu_ms);

        // SALVATAGGIO MAPPA 3: Nuvola ad ostacoli puri (senza pavimento)
        pcl::io::savePCDFileBinary(path_ + "plane_seg.pcd", *plane_seg_cloud);

        // 4. Riconversione finale in messaggio ROS2 per RTAB-Map
        sensor_msgs::msg::PointCloud2 output_msg;
        pcl::toROSMsg(*plane_seg_cloud, output_msg);
        output_msg.header = msg->header; // Preserva frame_id e timestamp
        
        publisher_->publish(output_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    std::string path_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlaneSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}
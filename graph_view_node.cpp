#include <QApplication>
#include <QMainWindow>
#include <QGraphicsView>
#include <QGraphicsScene>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QGraphicsTextItem>
#include <QGraphicsRectItem>      // для фона текста
#include <QMenuBar>
#include <QFileDialog>
#include <QMessageBox>
#include <QStatusBar>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QMap>
#include <QTimer>
#include <QVector3D>              // для работы с 3D-координатами
#include <QDebug>
#include <cmath>
#include <limits>

const QString DEFAULT_JSON_PATH = "/home/robot33-2/Documents/Martynova/nl_exp/marker_graph.json";

class GraphScene : public QGraphicsScene
{
public:
    GraphScene(QObject *parent = nullptr) : QGraphicsScene(parent) {}

    bool loadFromJson(const QString &filename)
    {
        clear();
        nodesMap_.clear();
        nodes3DPos_.clear();

        QFile file(filename);
        if (!file.open(QIODevice::ReadOnly)) {
            qDebug() << "Не удалось открыть файл:" << filename;
            return false;
        }

        QByteArray data = file.readAll();
        QJsonDocument doc = QJsonDocument::fromJson(data);
        if (doc.isNull()) {
            qDebug() << "Неверный JSON формат:" << filename;
            return false;
        }

        QJsonObject root = doc.object();
        if (!root.contains("edges") || !root.contains("markers")) {
            qDebug() << "JSON не содержит ключей 'edges' или 'markers'";
            return false;
        }

        QJsonArray edgesArray = root["edges"].toArray();
        QJsonObject markersObj = root["markers"].toObject();

        struct NodeData {
            QString id;
            double x, y, z;
        };
        QList<NodeData> nodeList;
        double minX = std::numeric_limits<double>::max();
        double maxX = std::numeric_limits<double>::lowest();
        double minY = std::numeric_limits<double>::max();
        double maxY = std::numeric_limits<double>::lowest();

        for (auto it = markersObj.begin(); it != markersObj.end(); ++it) {
            QString markerId = it.key();
            QJsonArray coords = it.value().toArray();
            if (coords.size() < 3) continue;
            double x = coords[0].toDouble();
            double y = coords[1].toDouble();
            double z = coords[2].toDouble();

            nodeList.append({markerId, x, y, z});
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;

            nodes3DPos_[markerId] = QVector3D(x, y, z);
        }

        if (nodeList.isEmpty()) {
            qDebug() << "Нет узлов для отображения";
            return false;
        }

        if (qFuzzyCompare(maxX - minX, 0.0)) { maxX = minX + 1.0; }
        if (qFuzzyCompare(maxY - minY, 0.0)) { maxY = minY + 1.0; }

        double margin = 50;
        double sceneW = width_;
        double sceneH = height_;
        double scaleX = (sceneW - 2*margin) / (maxX - minX);
        double scaleY = (sceneH - 2*margin) / (maxY - minY);
        double scale = std::min(scaleX, scaleY);
        double offsetX = margin - minX * scale;
        double offsetY = margin - minY * scale;

        auto toScene = [&](double x, double y) -> QPointF {
            return QPointF(offsetX + x * scale, offsetY + y * scale);
        };

        const double nodeRadius = 10.0;
        for (const NodeData &nd : nodeList) {
            QPointF pos = toScene(nd.x, nd.y);
            addEllipse(pos.x() - nodeRadius, pos.y() - nodeRadius,
                       2*nodeRadius, 2*nodeRadius,
                       QPen(Qt::black), QBrush(Qt::lightGray));
            QGraphicsTextItem *text = addText(nd.id);
            text->setPos(pos.x() + nodeRadius, pos.y() - nodeRadius);
            nodesMap_[nd.id] = pos;
        }

        // Отрисовка ребер с отображением углов
        for (const QJsonValue &edgeVal : edgesArray) {
            QJsonArray edgePair = edgeVal.toArray();
            if (edgePair.size() < 2) continue;
            QString from = edgePair[0].toString();
            QString to   = edgePair[1].toString();
            
            // Получаем угол (третье значение в массиве)
            bool hasAngle = false;
            double angle = 0.0;
            if (edgePair.size() >= 3) {
                angle = edgePair[2].toDouble();
                hasAngle = true;
            }

            if (nodesMap_.contains(from) && nodesMap_.contains(to)) {
                QPointF p1 = nodesMap_[from];
                QPointF p2 = nodesMap_[to];

                // Рисуем линию ребра
                addLine(p1.x(), p1.y(), p2.x(), p2.y(), QPen(Qt::blue, 2));

                // Отображаем угол, если он есть в JSON
                if (hasAngle) {
                    // Преобразуем радианы в градусы для удобства отображения
                    double angleDeg = angle * 180.0 / M_PI;
                    QString angleText = QString::number(angle, 'f', 2) + " rad\n" + 
                                       QString::number(angleDeg, 'f', 1) + "°";
                    
                    // Вычисляем позицию для текста (середина ребра со смещением)
                    QPointF mid = (p1 + p2) / 2.0;
                    QPointF dir = p2 - p1;
                    QPointF perp(-dir.y(), dir.x());
                    if (perp.manhattanLength() > 0) {
                        perp = perp / std::hypot(perp.x(), perp.y()) * 15.0;
                    }
                    QPointF textPos = mid + perp;

                    // Добавляем текст с углом
                    QGraphicsTextItem *angleItem = addText(angleText);
                    angleItem->setPos(textPos);
                    angleItem->setDefaultTextColor(Qt::darkRed);
                    angleItem->setZValue(3);
                    angleItem->setFont(QFont("Arial", 8));

                    // Добавляем фон для текста
                    QGraphicsRectItem *bg = addRect(angleItem->boundingRect().translated(textPos),
                                                    QPen(Qt::NoPen), QBrush(QColor(255,255,200,200)));
                    bg->setZValue(2);
                    angleItem->setParentItem(bg);
                }
            }
        }

        setSceneRect(0, 0, sceneW, sceneH);
        return true;
    }

    void setSceneSize(int w, int h) {
        width_ = w;
        height_ = h;
        setSceneRect(0, 0, w, h);
    }

private:
    QMap<QString, QPointF> nodesMap_;
    QMap<QString, QVector3D> nodes3DPos_;
    int width_ = 800, height_ = 600;
};

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    MainWindow(QWidget *parent = nullptr) : QMainWindow(parent), autoLoadDone_(false)
    {
        setWindowTitle("Graph Viewer - Angle Display");
        resize(900, 700);

        view_ = new QGraphicsView(this);
        view_->setRenderHint(QPainter::Antialiasing);
        setCentralWidget(view_);

        scene_ = new GraphScene(this);
        view_->setScene(scene_);
        scene_->setSceneSize(800, 600);

        // Создаем меню
        QMenuBar *menuBar = new QMenuBar(this);
        QMenu *fileMenu = menuBar->addMenu("Файл");
        QAction *openAction = fileMenu->addAction("Открыть JSON...");
        QAction *exitAction = fileMenu->addAction("Выход");
        setMenuBar(menuBar);
        
        // Создаем статус бар
        statusBar()->showMessage("Готов к работе");
        
        // Подключаем действия
        connect(openAction, &QAction::triggered, this, &MainWindow::openJsonFile);
        connect(exitAction, &QAction::triggered, this, &QWidget::close);
    }

protected:
    void showEvent(QShowEvent *event) override
    {
        QMainWindow::showEvent(event);
        if (!autoLoadDone_) {
            autoLoadDone_ = true;
            QTimer::singleShot(100, this, [this]() {
                loadGraphFromFile(DEFAULT_JSON_PATH);
            });
        }
    }

public slots:
    void loadGraphFromFile(const QString &path)
    {
        if (!QFile::exists(path)) {
            statusBar()->showMessage("Файл не найден: " + path, 5000);
            qDebug() << "Файл не найден:" << path;
            QMessageBox::warning(this, "Ошибка", "Файл не найден:\n" + path);
            return;
        }

        if (scene_->loadFromJson(path)) {
            scene_->setSceneSize(view_->viewport()->width(), view_->viewport()->height());
            view_->fitInView(scene_->sceneRect(), Qt::KeepAspectRatio);
            statusBar()->showMessage("Загружен: " + path + " (отображаются углы)", 3000);
            qDebug() << "Граф успешно загружен из" << path;
        } else {
            statusBar()->showMessage("Ошибка загрузки: " + path, 5000);
            qDebug() << "Ошибка загрузки из" << path;
            QMessageBox::warning(this, "Ошибка", "Не удалось загрузить граф из файла:\n" + path);
        }
    }

private slots:
    void openJsonFile()
    {
        QString fileName = QFileDialog::getOpenFileName(this,
                                                        "Выберите JSON файл с графом", 
                                                        QDir::homePath(),
                                                        "JSON files (*.json);;All files (*)");
        if (fileName.isEmpty()) return;
        loadGraphFromFile(fileName);
    }

private:
    QGraphicsView *view_;
    GraphScene *scene_;
    bool autoLoadDone_;
};

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    MainWindow mainWin;
    mainWin.show();
    return app.exec();
}

#include "graph_view_node.moc"

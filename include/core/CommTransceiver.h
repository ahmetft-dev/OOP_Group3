#ifndef COMM_TRANSCEIVER_H
#define COMM_TRANSCEIVER_H

class CommTransceiver {
private:
    double range;

public:
    // Constructor
    explicit CommTransceiver(double range);

    // Getter
    double getRange() const;

    // Setter
    void setRange(double newRange);
};

#endif
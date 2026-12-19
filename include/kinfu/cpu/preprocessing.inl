template <typename T>
kinfu::cpu::Image<T>::Image(std::size_t imageWidth,
                            std::size_t imageHeight,
                            const T& value)
    : width(imageWidth), height(imageHeight) {
    if (imageWidth == 0 || imageHeight == 0 ||
        imageWidth > data.max_size() / imageHeight) {
        throw std::invalid_argument("Image dimensions are empty or too large");
    }
    data.assign(imageWidth * imageHeight, value);
}

template <typename T>
bool kinfu::cpu::Image<T>::isValid() const noexcept {
    return width > 0 && height > 0 && width <= data.max_size() / height &&
           data.size() == width * height;
}

template <typename T>
T& kinfu::cpu::Image<T>::operator()(std::size_t x, std::size_t y) {
    if (x >= width || y >= height || !isValid()) {
        throw std::out_of_range("Image coordinate or storage is invalid");
    }
    return data[y * width + x];
}

template <typename T>
const T& kinfu::cpu::Image<T>::operator()(std::size_t x, std::size_t y) const {
    if (x >= width || y >= height || !isValid()) {
        throw std::out_of_range("Image coordinate or storage is invalid");
    }
    return data[y * width + x];
}

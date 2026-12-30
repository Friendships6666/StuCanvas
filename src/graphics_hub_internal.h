#pragma once

namespace stucanvas::graphics {

namespace graphics_detail {
void renderSvgXNode(SkCanvas* canvas,
                    const stucanvas::svgx::SvgXNode& node,
                    const stucanvas::svgx::SvgXTransform& parentAbs);
} // namespace graphics_detail

struct GraphicsHub::Impl : public std::enable_shared_from_this<GraphicsHub::Impl> {
    struct ImageSlot {
        bool alive{false};
        bool inPool{false};
        bool pendingWrite{false};
        std::uint32_t generation{0};
        std::uint32_t width{0};
        std::uint32_t height{0};
        std::uint8_t msaaSamples{1};
        bool isMsaaRenderTarget{false};
        VkImage image{VK_NULL_HANDLE};
        void* allocation{nullptr};
        VkImageView colorView{VK_NULL_HANDLE};
        VkImage depthImage{VK_NULL_HANDLE};
        void* depthAllocation{nullptr};
        VkImageView depthView{VK_NULL_HANDLE};
        VkImageLayout layout{VK_IMAGE_LAYOUT_UNDEFINED};
        std::uint64_t lastSignalVal{0};
        std::uint64_t lastUsedEpoch{0};
        std::vector<float> rawLinearRgba32f{};
        VkDeviceMemory dedicatedMemory{VK_NULL_HANDLE};
        std::uint64_t allocationSize{0};
        int exportedMemoryFd{-1};
        VkSemaphore vortexDoneSem{VK_NULL_HANDLE};
        int vortexDoneSemFd{-1};
    };

    struct BufferSlot {
        bool alive{false};
        bool inPool{false};
        bool hostVisible{true};
        std::uint64_t sizeBytes{0};
        VkBufferUsageFlags usage{0};
        VkBuffer buffer{VK_NULL_HANDLE};
        void* allocation{nullptr};
        VkDeviceAddress deviceAddress{0};
        std::uint64_t lastSignalVal{0};
        std::uint64_t lastUsedEpoch{0};
    };

    struct PresentWindowSlot {
        bool alive{false};
        SDL_Window* sdlWindow{nullptr};
        SDL_WindowID sdlWindowId{0};
        VkSurfaceKHR surface{VK_NULL_HANDLE};
        VkSwapchainKHR swapchain{VK_NULL_HANDLE};
        VkFormat swapchainFormat{VK_FORMAT_B8G8R8A8_UNORM};
        VkExtent2D swapchainExtent{0, 0};
        std::vector<VkImage> swapchainImages{};
        std::vector<VkSemaphore> imageAvailableSems{};
        std::vector<VkSemaphore> renderFinishedSems{};
        std::vector<std::uint64_t> syncSlotTimelines{};
        std::size_t frameSyncIndex{0};
        WindowPresentMode presentMode{WindowPresentMode::VSync};
        bool needsRecreate{false};
        bool closedByUser{false};
    };

    struct PendingTask {
        enum class Kind : std::uint8_t {
            RenderSvgX,
            RenderVortex3D,
            BlendImages,
            EncodeVideoFrame,
            PresentWindow,
            DrawImGui,
            RetireImage,
            RenderVector3D
        };
        struct VectorBatch {
            enum class Kind : std::uint8_t { Points = 0, Lines = 1, Mesh = 2, CustomMesh = 3, Path = 4 };
            Kind kind{Kind::Points};
            stucanvas::art::VectorArtNode art{};
            stucanvas::art::CustomShaderArtNode customArt{};
            std::vector<float> data{};
            std::vector<std::uint32_t> indices{};
            std::uint32_t count{0};
            std::array<float, 4> pathFill{}, pathOrigin{}, pathU{}, pathV{}, pathBounds{};
            std::uint32_t pathFillRule{0};
            bool hasPathFill{false};
            float strokeProgress{1.0f};
            stucanvas::svgx::SvgXLineCap strokeCap{stucanvas::svgx::SvgXLineCap::Round};
        };
        struct VectorScenePayload {
            std::array<float, 16> vp{};
            std::array<float, 3> camPos{};
            std::array<float, 3> lightDir{};
            std::array<float, 3> ambientColorLinearRgb{0.25f, 0.30f, 0.42f};
            std::array<float, 4> clearColor{};
            std::vector<float> lights{}; // 12 floats per VectorLightGpu
            std::uint32_t lightCount{0};
            std::vector<VectorBatch> batches{};
        };
        Kind kind{Kind::RenderSvgX};
        std::uint8_t msaaSamples{1};
        GpuImageHandle target{};
        GpuImageHandle background{};
        std::shared_ptr<const stucanvas::svgx::SvgXDocument> svgDoc{};
        Mat4dColMajor svgPerspective{Mat4dColMajor::identity()};
        bool hasSvgPerspective{false};
        std::vector<BlendLayer> blendLayers{};
        std::optional<BlendCustomShader> blendCustomShader{};
        VideoEncoderHandle videoEncoder{};
        std::int64_t videoPts{0};
        PresentWindowHandle presentWindow{};
        std::function<void()> imGuiCallback{};
        std::uint64_t assignedTimeline{0};
        std::shared_ptr<vortex::SceneData> vortexScene{};
        vortex::RenderReceipt vortexReceipt{};
        VectorScenePayload vectorPayload{};
    };

    static std::shared_ptr<int> wrapFd(int fd);

    struct RetiredGpuResources {
        std::uint64_t signalValue{0};
        VkCommandBuffer cmd{VK_NULL_HANDLE};
        VkDescriptorPool descPool{VK_NULL_HANDLE};
        bool ownsDescPool{false};
        VkDescriptorSet descSet{VK_NULL_HANDLE};
        std::vector<VkImageView> views{};
        VkFramebuffer fb{VK_NULL_HANDLE};
        VkBuffer layerBuf{VK_NULL_HANDLE};
        void* layerAlloc{nullptr};
        GpuImageHandle retiredImage{};
        std::vector<GpuImageHandle> pinnedHandles{};
        std::shared_ptr<void> pinnedVideoFrame{};
        std::vector<std::pair<VkBuffer, void*>> extraBuffers{};
    };
    std::mutex poolMutex;

    std::uint32_t vulkanApiVersion{VK_API_VERSION_1_3};
    VkInstance instance{VK_NULL_HANDLE};
    VkDebugUtilsMessengerEXT debugMessenger{VK_NULL_HANDLE};
    VkPhysicalDevice physicalDevice{VK_NULL_HANDLE};
    VkDevice device{VK_NULL_HANDLE};
    VkQueue graphicsQueue{VK_NULL_HANDLE};
    std::uint32_t graphicsQueueFamily{0};
    std::uint32_t videoEncodeQueueFamily{UINT32_MAX};
    std::uint32_t videoEncodeQueueCount{0};
    VkCommandPool commandPool{VK_NULL_HANDLE};
    void* allocator{nullptr};

    skgpu::VulkanExtensions vkExtensions;
    sk_sp<skgpu::VulkanMemoryAllocator> skiaAllocator;
    sk_sp<GrDirectContext> grContext;
    std::unique_ptr<detail::ffmpeg::FfmpegVulkanEncoderContext> ffmpegCtx;
    std::atomic<bool> imguiInitialized{false};
    SDL_Window* imguiWindow{nullptr};
    VkRenderPass imguiRenderPass{VK_NULL_HANDLE};
    std::uint8_t imguiMsaaSamples{0};
    VkSampleCountFlags supportedMsaaMask{VK_SAMPLE_COUNT_1_BIT};
    std::uint8_t maxSupportedMsaaSamples{1};
    std::atomic<std::uint8_t> defaultMsaaSamples{8};

    bool validationActive{false};
    bool messengerActive{false};
    bool shaderObjectEnabled{false};
    bool sdlInitialized{false};
    bool sdlAudioSubsysInitialized{false};
    bool windowPresentationEnabled{false};
    SDL_AudioStream* sdlAudioStream{nullptr};
    std::uint32_t sdlAudioSampleRate{0};
    std::uint32_t sdlAudioChannels{0};
    std::mutex audioBridgeMutex{};
    GraphicsHub::AudioFrameHook audioFrameHook{};
    std::string deviceNameStr;
    std::string cacheDirStr;
    std::atomic<std::uint64_t> validationErrorCount{0};

    VkSemaphore timelineSemaphore{VK_NULL_HANDLE};
    std::atomic<std::uint64_t> nextTimelineVal{0};

    PFN_vkCreateShadersEXT pfnCreateShaders{nullptr};
    PFN_vkGetShaderBinaryDataEXT pfnGetShaderBinaryData{nullptr};
    PFN_vkDestroyShaderEXT pfnDestroyShader{nullptr};
    PFN_vkCmdBindShadersEXT pfnCmdBindShaders{nullptr};

    VkDescriptorSetLayout blendDescLayout{VK_NULL_HANDLE};
    VkPipelineLayout blendPipeLayout{VK_NULL_HANDLE};
    VkDescriptorPool blendDescPool{VK_NULL_HANDLE};
    VkShaderEXT blendShader{VK_NULL_HANDLE};
    std::unordered_map<std::uint64_t, VkShaderEXT> customBlendShaderCache{};

    VkDescriptorSetLayout nv12DescLayout{VK_NULL_HANDLE};
    VkPipelineLayout nv12PipeLayout{VK_NULL_HANDLE};
    VkDescriptorPool nv12DescPool{VK_NULL_HANDLE};
    VkShaderEXT nv12Shader{VK_NULL_HANDLE};

    std::unique_ptr<vortex::OptixRenderer> vortexRenderer{};

    // Stateless-API automatic content-addressed geometry cache with EpochGC deferred reclamation
    struct CachedVortexMesh {
        vortex::MeshAsset asset{};
        std::uint64_t lastUsedEpoch{0U};
    };
    struct CachedVortexVolume {
        vortex::VolumeAsset asset{};
        std::uint64_t lastUsedEpoch{0U};
    };
    struct CachedBrepTessellation {
        // OCCT recycles numeric shape handles. Pin the shared owner until epoch eviction.
        stucanvas::modeling::Brep3d owner{};
        stucanvas::modeling::Mesh3d mesh{};
        std::uint64_t lastUsedEpoch{0U};
    };
    static constexpr std::uint64_t kVortexCacheGcHorizon = 8U;
    std::uint64_t vortexCacheEpoch{0U};
    vortex::Id nextVortexMeshAssetId{1U};
    vortex::Id nextVortexVolumeAssetId{1U};
    std::unordered_map<std::uint64_t, CachedVortexMesh> vortexMeshCache{};
    std::unordered_map<std::uint64_t, CachedVortexVolume> vortexVolumeCache{};
    std::unordered_map<std::uint64_t, CachedBrepTessellation> vortexBrepTessCache{};

    void sweepVortexCacheEpochGC();

    bool externalInteropEnabled{false};
    PFN_vkGetMemoryFdKHR pfnGetMemoryFdKHR{nullptr};
    PFN_vkGetSemaphoreFdKHR pfnGetSemaphoreFdKHR{nullptr};
    bool externalMemoryHostEnabled{false};
    std::size_t minImportedHostPointerAlignment{4096U};
    PFN_vkGetMemoryHostPointerPropertiesEXT pfnGetMemoryHostPointerPropertiesEXT{nullptr};

    PFN_vkCmdSetPolygonModeEXT pfnCmdSetPolygonModeEXT{nullptr};
    PFN_vkCmdSetRasterizationSamplesEXT pfnCmdSetRasterizationSamplesEXT{nullptr};
    PFN_vkCmdSetSampleMaskEXT pfnCmdSetSampleMaskEXT{nullptr};
    PFN_vkCmdSetAlphaToCoverageEnableEXT pfnCmdSetAlphaToCoverageEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEnableEXT pfnCmdSetColorBlendEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEquationEXT pfnCmdSetColorBlendEquationEXT{nullptr};
    PFN_vkCmdSetColorWriteMaskEXT pfnCmdSetColorWriteMaskEXT{nullptr};
    PFN_vkCmdSetVertexInputEXT pfnCmdSetVertexInputEXT{nullptr};

    VkPipelineLayout vectorPipeLayout{VK_NULL_HANDLE};
    VkShaderEXT vectorPointVert{VK_NULL_HANDLE};
    VkShaderEXT vectorPointFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorLineVert{VK_NULL_HANDLE};
    VkShaderEXT vectorLineFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorMeshVert{VK_NULL_HANDLE};
    VkShaderEXT vectorMeshFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorPathFillVert{VK_NULL_HANDLE}, vectorPathFillFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorPathSample{VK_NULL_HANDLE};
    VkPipelineLayout vectorPathSampleLayout{VK_NULL_HANDLE};

    struct CustomShaderPair {
        VkShaderEXT vert{VK_NULL_HANDLE};
        VkShaderEXT frag{VK_NULL_HANDLE};
    };
    std::unordered_map<std::uint64_t, CustomShaderPair> customShaderCache{};

    struct ShaderBinCacheHeader {
        std::uint32_t magic{0x5343424EU}; // "SCBN"
        std::uint32_t headerVersion{2U};
        std::uint32_t vendorId{0};
        std::uint32_t deviceId{0};
        std::uint32_t driverVersion{0};
        std::uint32_t shaderBinaryVersion{0};
        std::uint8_t pipelineCacheUuid[VK_UUID_SIZE]{};
        std::uint8_t shaderBinaryUuid[VK_UUID_SIZE]{};
        std::uint64_t hash{0};
        std::uint64_t vertBinarySize{0};
        std::uint64_t fragBinarySize{0};
    };

    std::filesystem::path getShaderCacheDirPath() const;

    std::filesystem::path makeShaderBinCachePath(std::string_view prefix, std::uint64_t hash) const;

    bool isShaderBinHeaderValid(const ShaderBinCacheHeader& hdr, std::uint64_t expectedHash, bool expectPair) const noexcept;

    ShaderBinCacheHeader makeShaderBinHeader(std::uint64_t hash, std::uint64_t vertSize, std::uint64_t fragSize) const noexcept;

    bool tryLoadLinkedShaderPairFromBin(const std::filesystem::path& binPath,
                                        std::uint64_t expectedHash,
                                        const VkPushConstantRange& pcRange,
                                        CustomShaderPair& outPair);

    void saveLinkedShaderPairToBin(const std::filesystem::path& binPath,
                                   std::uint64_t sourceHash,
                                   const CustomShaderPair& pair);

    CustomShaderPair createLinkedShaderPairFromSpirv(const void* vCode, std::size_t vSize,
                                                     const void* fCode, std::size_t fSize,
                                                     const VkPushConstantRange& pcRange,
                                                     const char* errorTag);

    VkShaderEXT createOrLoadComputeShader(std::string_view cachePrefix,
                                          const void* spirvCode, std::size_t spirvSize,
                                          VkDescriptorSetLayout descLayout,
                                          const VkPushConstantRange& pcRange,
                                          const char* errorTag);

    CustomShaderPair getOrCompileCustomSlangShader(const stucanvas::art::CustomShaderArtNode& customArt);

    VkShaderEXT compileOrGetCustomBlendShader(std::string_view slangSource);

    std::uint32_t gpuVendorId{0};
    std::uint32_t gpuDeviceId{0};
    std::uint32_t gpuDriverVersion{0};
    std::uint32_t gpuShaderBinaryVersion{0};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuPipelineCacheUuid{};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuShaderBinaryUuid{};
    bool enableShaderCache{true};

    GpuImageHandle dispatchVortexScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const ArtScene3DConfig& config);

    std::string configuredVortexOptixIrPath;

    static void computeCreaseSplitCornerNormals(
        const double* pPtr,
        std::uint32_t vCount,
        const std::uint32_t* iPtr,
        std::uint32_t tCount,
        std::vector<float>& outCornerNormals);

    struct SubmittedBatch {
        std::uint64_t batchId{0};
        std::uint64_t epoch{0};
        std::vector<PendingTask> tasks{};
    };

    StuCanvas::utils::PinnedVector<ImageSlot, 1> images;
    std::vector<BufferSlot> buffers;
    std::vector<PresentWindowSlot> presentWindows;
    std::vector<PendingTask> pendingTasks;
    std::deque<RetiredGpuResources> retireQueue;
    std::deque<std::uint64_t> inFlightBatchTimelines;
    std::uint64_t lastSubmittedSignal{0};
    std::atomic<std::uint64_t> currentEpoch{1};

    std::deque<SubmittedBatch> batchQueue;
    std::size_t batchQueueCapacity{1};
    std::uint64_t nextBatchId{0};
    std::uint64_t completedBatchId{0};
    std::mutex batchSyncMutex;
    std::condition_variable batchSyncCv;
    std::exception_ptr workerException{};
    std::atomic<bool> workerStopRequested{false};
    std::jthread gpuWorkerThread;

    explicit Impl(const GraphicsHubConfig& config);

    ~Impl();

    static constexpr std::uint64_t kMaxIdlePoolBytes = 256ULL * 1024ULL * 1024ULL;
    static constexpr std::uint64_t kMaxIdleBufferPoolBytes = 64ULL * 1024ULL * 1024ULL;

    static std::uint64_t estimateSlotBytes(const ImageSlot& slot) noexcept;

    void destroyImageSlot(ImageSlot& slot) noexcept;

    VkImageView getOrCreateImageColorView(ImageSlot& slot);

    VkImageView getOrCreateImageDepthView(ImageSlot& slot);

    std::size_t acquirePooledHostBuffer(VkDeviceSize minBytes, VkBufferUsageFlags usage,
                                        VkBuffer& outBuffer, void*& outAllocation,
                                        VkDeviceAddress& outDeviceAddress);

    void releasePooledHostBuffer(std::size_t slotIdx, std::uint64_t signalVal) noexcept;

    void signalTimelineEmpty(std::uint64_t signalVal);

    GpuImageHandle makeImageHandle(std::size_t slotIdx, std::uint32_t generation);

    void reclaimCompleted(bool forceAll) noexcept;

    void stopGpuWorker() noexcept;

    void drainGpuWorker();

    void waitTimelineCounter(std::uint64_t value);

    void runGpuWorker() noexcept;

    void executeBatch(SubmittedBatch& batch);

    void cleanup() noexcept;

    void initBlendPipeline();

    void initNv12Pipeline();

    void initVectorPipelines();

    ImageSlot& getImageSlot(const GpuImageHandle& handle);

    [[nodiscard]] std::uint8_t clampMsaaSamples(std::uint8_t requested) const noexcept;
    [[nodiscard]] std::uint8_t resolveMsaaSamples(std::uint8_t requested) const noexcept;
    [[nodiscard]] static constexpr VkSampleCountFlagBits toVkSampleCount(std::uint8_t samples) noexcept {
        if (samples >= 8U) return VK_SAMPLE_COUNT_8_BIT;
        if (samples >= 4U) return VK_SAMPLE_COUNT_4_BIT;
        if (samples >= 2U) return VK_SAMPLE_COUNT_2_BIT;
        return VK_SAMPLE_COUNT_1_BIT;
    }

    GpuImageHandle acquirePooledImage(std::uint32_t width,
                                        std::uint32_t height,
                                        std::uint8_t msaaSamples);

    GpuImageHandle acquirePooledMsaaImage(std::uint32_t width,
                                          std::uint32_t height,
                                          std::uint8_t msaaSamples,
                                          bool withDepth);

    GpuImageHandle acquireExternalVortexImage(std::uint32_t width, std::uint32_t height);

    PresentWindowSlot& getPresentWindowSlot(PresentWindowHandle handle);

    void destroySwapchainResources(PresentWindowSlot& ws) noexcept;

    void createSwapchainResources(PresentWindowSlot& ws);

    sk_sp<SkSurface> wrapImageSurface(ImageSlot& slot);

    void syncImageLayoutFromSurface(ImageSlot& slot, SkSurface* surface);
};

} // namespace stucanvas::graphics

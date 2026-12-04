/***************************************************************************
 * Copyright (c) 2026 Tian Yuxuan (Friendships666)                          *
 * Distributed under the terms of the MIT License.                          *
 ***************************************************************************/

#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <memory_resource>
#include <new>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace StuCanvas::utils
{
    // =============================================================================
    // 1. 全局类型 ID 生成器 (0 开销连续整数)
    // =============================================================================
    class TypeRegistry
    {
    private:

        inline static std::atomic< uint32_t > s_counter{ 0 };

    public:

        template < typename T >
        [[nodiscard]] static uint32_t get_id () noexcept
        {
            static const uint32_t id = s_counter++;
            return id;
        }
    };

    // =============================================================================
    // 2. 工业级防内存浪费的阶梯扩容算子
    // =============================================================================
    [[nodiscard]] inline size_t compute_smart_growth ( size_t old_cap, size_t required ) noexcept
    {
        if ( old_cap == 0 )
            return std::max< size_t > ( 256, required );

        size_t new_cap = old_cap;
        constexpr size_t THRESHOLD_SMALL = 16 * 1024 * 1024;    // 16 MB
        constexpr size_t THRESHOLD_LARGE = 256 * 1024 * 1024;   // 256 MB
        constexpr size_t STEP_CHUNK = 256 * 1024 * 1024;        // 256 MB 固定步长

        while ( new_cap < required )
        {
            if ( new_cap < THRESHOLD_SMALL )
            {
                new_cap *= 2;   // 小型数据快速翻倍
            }
            else if ( new_cap < THRESHOLD_LARGE )
            {
                new_cap += new_cap / 2;   // 中型数据 1.5 倍
            }
            else
            {
                new_cap += STEP_CHUNK;   // GB 级数据按 256MB 阶梯切块，杜绝浪费几个 GB
            }
        }
        return new_cap;
    }

    // =============================================================================
    // 3. 动态缓冲组件 (DynamicBuffer<T>) - 全面支持 GB 级超大数组
    // =============================================================================
    template < typename T >
    class DynamicBuffer
    {
    private:

        T* m_data = nullptr;
        size_t m_size = 0;
        size_t m_capacity = 0;
        std::pmr::memory_resource* m_resource = std::pmr::get_default_resource ();

        void grow ( size_t min_capacity )
        {
            size_t new_cap = compute_smart_growth ( m_capacity, min_capacity );
            T* new_data = static_cast< T* > ( m_resource->allocate ( new_cap * sizeof ( T ), alignof ( T ) ) );

            if ( m_data )
            {
                if constexpr ( std::is_trivially_copyable_v< T > )
                {
                    std::memcpy ( new_data, m_data, m_size * sizeof ( T ) );
                }
                else
                {
                    for ( size_t i = 0; i < m_size; ++i )
                    {
                        ::new ( static_cast< void* > ( new_data + i ) ) T ( std::move ( m_data[ i ] ) );
                        m_data[ i ].~T ();
                    }
                }
                m_resource->deallocate ( m_data, m_capacity * sizeof ( T ), alignof ( T ) );
            }

            m_data = new_data;
            m_capacity = new_cap;
        }

    public:

        using value_type = T;
        using iterator = T*;
        using const_iterator = const T*;

        DynamicBuffer () noexcept = default;

        explicit DynamicBuffer ( std::pmr::memory_resource* mr ) noexcept
            : m_resource ( mr ? mr : std::pmr::get_default_resource () )
        {
        }

        ~DynamicBuffer () noexcept
        {
            clear ();
            if ( m_data && m_resource )
            {
                m_resource->deallocate ( m_data, m_capacity * sizeof ( T ), alignof ( T ) );
            }
        }

        DynamicBuffer ( DynamicBuffer&& other ) noexcept
            : m_data ( other.m_data ),
              m_size ( other.m_size ),
              m_capacity ( other.m_capacity ),
              m_resource ( other.m_resource )
        {
            other.m_data = nullptr;
            other.m_size = 0;
            other.m_capacity = 0;
        }

        DynamicBuffer& operator= ( DynamicBuffer&& other ) noexcept
        {
            if ( this != &other )
            {
                this->~DynamicBuffer ();
                m_data = other.m_data;
                m_size = other.m_size;
                m_capacity = other.m_capacity;
                m_resource = other.m_resource;
                other.m_data = nullptr;
                other.m_size = 0;
                other.m_capacity = 0;
            }
            return *this;
        }

        DynamicBuffer ( const DynamicBuffer& ) = delete;
        DynamicBuffer& operator= ( const DynamicBuffer& ) = delete;

        template < typename... Args >
        T& emplace_back ( Args&&... args )
        {
            if ( m_size == m_capacity ) [[unlikely]]
            {
                grow ( m_size + 1 );
            }
            T* target = m_data + m_size;

            std::pmr::polymorphic_allocator< std::byte > alloc ( m_resource );
            std::uninitialized_construct_using_allocator ( target, alloc, std::forward< Args > ( args )... );

            ++m_size;
            return *target;
        }

        inline T& push_back ( const T& val )
        {
            return emplace_back ( val );
        }
        inline T& push_back ( T&& val )
        {
            return emplace_back ( std::move ( val ) );
        }

        void reserve ( size_t cap )
        {
            if ( cap > m_capacity )
                grow ( cap );
        }

        void clear () noexcept
        {
            if constexpr ( !std::is_trivially_destructible_v< T > )
            {
                for ( size_t i = 0; i < m_size; ++i )
                {
                    m_data[ i ].~T ();
                }
            }
            m_size = 0;
        }

        void assign ( const T* first, const T* last )
        {
            clear ();
            const size_t count = static_cast< size_t > ( last - first );
            if ( count == 0 )
                return;
            reserve ( count );
            if constexpr ( std::is_trivially_copyable_v< T > )
            {
                std::memcpy ( m_data, first, count * sizeof ( T ) );
            }
            else
            {
                for ( size_t i = 0; i < count; ++i )
                {
                    ::new ( static_cast< void* > ( m_data + i ) ) T ( first[ i ] );
                }
            }
            m_size = count;
        }

        [[nodiscard]] std::span< T > span () noexcept
        {
            return { m_data, m_size };
        }
        [[nodiscard]] std::span< const T > span () const noexcept
        {
            return { m_data, m_size };
        }

        [[nodiscard]] T& operator[] ( size_t idx ) noexcept
        {
            return m_data[ idx ];
        }
        [[nodiscard]] const T& operator[] ( size_t idx ) const noexcept
        {
            return m_data[ idx ];
        }

        [[nodiscard]] size_t size () const noexcept
        {
            return m_size;
        }
        [[nodiscard]] size_t capacity () const noexcept
        {
            return m_capacity;
        }
        [[nodiscard]] bool empty () const noexcept
        {
            return m_size == 0;
        }
        [[nodiscard]] T* data () noexcept
        {
            return m_data;
        }
        [[nodiscard]] const T* data () const noexcept
        {
            return m_data;
        }

        iterator begin () noexcept
        {
            return m_data;
        }
        iterator end () noexcept
        {
            return m_data + m_size;
        }
        const_iterator begin () const noexcept
        {
            return m_data;
        }
        const_iterator end () const noexcept
        {
            return m_data + m_size;
        }
    };

    // =============================================================================
    // 4. 64 位无虚函数类型分发与自描述头
    // =============================================================================
    struct TypeOps
    {
        void ( *deleter ) ( void* ) noexcept;
        void ( *relocator ) ( void* dst, void* src ) noexcept;
    };

    template < typename T >
    static void unique_marker () noexcept
    {
    }

    template < typename T, void ( *Marker ) () noexcept >
    struct TypeDispatcher
    {
        static void solve_deleter ( void* ptr ) noexcept
        {
            reinterpret_cast< T* > ( ptr )->~T ();
        }

        static void solve_relocator ( void* dst, void* src ) noexcept
        {
            ::new ( dst ) T ( std::move ( *reinterpret_cast< T* > ( src ) ) );
            reinterpret_cast< T* > ( src )->~T ();
        }

        static constexpr TypeOps ops{ .deleter = &solve_deleter, .relocator = &solve_relocator };
    };

    // 升级为 64 位偏移：完美支持 GB/TB 级寻址
    struct alignas ( 8 ) ObjectHeader
    {
        size_t object_offset;
        size_t next_oh_offset;
        const TypeOps* ops;
    };
    static_assert ( sizeof ( ObjectHeader ) == 24, "ObjectHeader size must be 24 bytes!" );

    // 64 字节对齐的头部元数据
    struct alignas ( 64 ) FlexHeader
    {
        size_t buffer_size;
        size_t buffer_capacity;
        size_t page_table_cap;
        size_t last_oh_offset;
        void** page_table;
        bool all_trivially_relocatable;
    };
    constexpr size_t FLEX_HEADER_SIZE = sizeof ( FlexHeader );   // 严格 64 字节

    // =============================================================================
    // 5. GB 级高吞吐 FlexVector 主容器
    // =============================================================================
    template < size_t PageSize = 64 >
    class FlexVector
    {
        static_assert ( ( PageSize & ( PageSize - 1 ) ) == 0, "PageSize must be a power of 2!" );

    public:

        using allocator_type = std::pmr::polymorphic_allocator< std::byte >;
        static constexpr size_t INVALID_OFFSET = std::numeric_limits< size_t >::max ();

    private:

        // 升级为 8 字节 Slot，单页仅 512 字节，按需分配，零碎片浪费
        struct Slot
        {
            size_t offset = INVALID_OFFSET;
        };

        struct Page
        {
            Slot slots[ PageSize ];
        };

        std::byte* m_buffer = nullptr;
        std::pmr::memory_resource* m_resource = nullptr;

        inline FlexHeader* get_header () noexcept
        {
            [[assume ( m_buffer != nullptr )]];
            return reinterpret_cast< FlexHeader* > ( m_buffer - FLEX_HEADER_SIZE );
        }

        inline const FlexHeader* get_header () const noexcept
        {
            [[assume ( m_buffer != nullptr )]];
            return reinterpret_cast< const FlexHeader* > ( m_buffer - FLEX_HEADER_SIZE );
        }

        static constexpr size_t constexpr_log2 ( size_t n ) noexcept
        {
            size_t res = 0;
            while ( n > 1 )
            {
                n >>= 1;
                res++;
            }
            return res;
        }

        static constexpr size_t Shift = constexpr_log2 ( PageSize );
        static constexpr size_t Mask = PageSize - 1;

        void init_buffer ()
        {
            constexpr size_t InitialBufCap = 256;
            size_t total_bytes = FLEX_HEADER_SIZE + InitialBufCap;

            void* ptr = m_resource->allocate ( total_bytes, 64 );
            if ( !ptr ) [[unlikely]]
                throw std::bad_alloc ();

            FlexHeader* h = reinterpret_cast< FlexHeader* > ( ptr );
            h->buffer_size = 0;
            h->buffer_capacity = InitialBufCap;
            h->page_table_cap = 0;
            h->last_oh_offset = INVALID_OFFSET;
            h->page_table = nullptr;
            h->all_trivially_relocatable = true;

            m_buffer = reinterpret_cast< std::byte* > ( h + 1 );
        }

        void grow_page_table ( size_t needed_pages )
        {
            FlexHeader* h = get_header ();
            size_t old_cap = h->page_table_cap;
            size_t new_cap = old_cap == 0 ? 4 : old_cap * 2;
            while ( new_cap < needed_pages )
            {
                new_cap *= 2;
            }

            void** new_table =
                static_cast< void** > ( m_resource->allocate ( new_cap * sizeof ( void* ), alignof ( void* ) ) );
            if ( !new_table ) [[unlikely]]
                throw std::bad_alloc ();

            if ( h->page_table )
            {
                std::memcpy ( new_table, h->page_table, old_cap * sizeof ( void* ) );
                m_resource->deallocate ( h->page_table, old_cap * sizeof ( void* ), alignof ( void* ) );
            }

            std::memset ( new_table + old_cap, 0, ( new_cap - old_cap ) * sizeof ( void* ) );
            h->page_table = new_table;
            h->page_table_cap = new_cap;
        }

        Page* allocate_page ()
        {
            Page* p = static_cast< Page* > ( m_resource->allocate ( sizeof ( Page ), alignof ( Page ) ) );
            if ( !p ) [[unlikely]]
                throw std::bad_alloc ();
            // 0xFF 对应 size_t 的最大值 (INVALID_OFFSET)
            std::memset ( static_cast< void* > ( p->slots ), 0xFF, sizeof ( p->slots ) );
            return p;
        }

        void grow_buffer ( size_t required_bytes )
        {
            FlexHeader* h = get_header ();
            size_t old_cap = h->buffer_capacity;

            // 🌟 启用阶梯扩容：GB 级别按 256MB 步进，不再盲目翻倍
            size_t new_cap = compute_smart_growth ( old_cap, required_bytes );

            constexpr size_t BufferAlignment = 64;
            size_t old_total = FLEX_HEADER_SIZE + old_cap;
            size_t new_total = FLEX_HEADER_SIZE + new_cap;

            void* new_ptr = m_resource->allocate ( new_total, BufferAlignment );
            if ( !new_ptr ) [[unlikely]]
                throw std::bad_alloc ();

            FlexHeader* new_h = reinterpret_cast< FlexHeader* > ( new_ptr );
            std::memcpy ( new_h, h, FLEX_HEADER_SIZE );
            new_h->buffer_capacity = new_cap;
            std::byte* new_buf = reinterpret_cast< std::byte* > ( new_h + 1 );

            if ( m_buffer )
            {
                if ( h->buffer_size > 0 )
                {
                    if ( h->all_trivially_relocatable )
                    {
                        std::memcpy ( new_buf, m_buffer, h->buffer_size );
                    }
                    else
                    {
                        size_t curr_oh_offset = 0;
                        while ( curr_oh_offset != INVALID_OFFSET )
                        {
                            auto* old_oh = reinterpret_cast< ObjectHeader* > ( m_buffer + curr_oh_offset );
                            ::new ( static_cast< void* > ( new_buf + curr_oh_offset ) ) ObjectHeader ( *old_oh );
                            if ( old_oh->ops != nullptr )
                                old_oh->ops->relocator ( new_buf + old_oh->object_offset, m_buffer + old_oh->object_offset );
                            curr_oh_offset = old_oh->next_oh_offset;
                        }
                    }
                }
                m_resource->deallocate ( h, old_total, BufferAlignment );
            }

            m_buffer = new_buf;
        }

    public:

        FlexVector () noexcept : m_resource ( std::pmr::get_default_resource () )
        {
        }

        explicit FlexVector ( std::pmr::memory_resource* mr ) noexcept
            : m_resource ( mr ? mr : std::pmr::get_default_resource () )
        {
        }

        explicit FlexVector ( allocator_type alloc ) noexcept : m_resource ( alloc.resource () )
        {
        }

        ~FlexVector () noexcept
        {
            if ( m_buffer )
            {
                clear ();
                FlexHeader* h = get_header ();
                for ( size_t i = 0; i < h->page_table_cap; ++i )
                {
                    if ( h->page_table[ i ] )
                    {
                        m_resource->deallocate ( h->page_table[ i ], sizeof ( Page ), alignof ( Page ) );
                    }
                }
                if ( h->page_table )
                {
                    m_resource->deallocate ( h->page_table, h->page_table_cap * sizeof ( void* ), alignof ( void* ) );
                }
                size_t total_bytes = FLEX_HEADER_SIZE + h->buffer_capacity;
                m_resource->deallocate ( h, total_bytes, 64 );
            }
        }

        FlexVector ( const FlexVector& ) = delete;
        FlexVector& operator= ( const FlexVector& ) = delete;

        FlexVector ( FlexVector&& other ) noexcept : m_buffer ( other.m_buffer ), m_resource ( other.m_resource )
        {
            other.m_buffer = nullptr;
        }

        FlexVector& operator= ( FlexVector&& other ) noexcept
        {
            if ( this != &other )
            {
                FlexVector previous ( std::move ( other ) );
                std::swap ( m_buffer, previous.m_buffer );
                std::swap ( m_resource, previous.m_resource );
            }
            return *this;
        }

        // =====================================================================
        // 🚀 单组件接口 (支持超大规模单对象就地平铺)
        // =====================================================================
        template < typename T, typename... Args >
        T& set ( Args&&... args )
        {
            const uint32_t type_id = TypeRegistry::get_id< T > ();
            const size_t page_idx = type_id >> Shift;
            const size_t slot_idx = type_id & Mask;

            if ( !m_buffer ) [[unlikely]]
            {
                init_buffer ();
            }

            FlexHeader* h = get_header ();
            if ( page_idx >= h->page_table_cap ) [[unlikely]]
            {
                grow_page_table ( page_idx + 1 );
                h = get_header ();
            }

            if ( !h->page_table[ page_idx ] ) [[unlikely]]
            {
                h->page_table[ page_idx ] = allocate_page ();
            }

            auto* page = reinterpret_cast< Page* > ( h->page_table[ page_idx ] );
            const size_t existing_offset = page->slots[ slot_idx ].offset;

            auto construct_at = [ this ] ( void* target, auto&&... ctor_args )
            {
                std::pmr::polymorphic_allocator< std::byte > alloc ( m_resource );
                return std::uninitialized_construct_using_allocator (
                    reinterpret_cast< T* > ( target ), alloc, std::forward< decltype ( ctor_args ) > ( ctor_args )... );
            };

            if ( existing_offset != INVALID_OFFSET )
            {
                auto* existing_obj = reinterpret_cast< T* > ( m_buffer + existing_offset );
                existing_obj->~T ();
                try
                {
                    return *construct_at ( existing_obj, std::forward< Args > ( args )... );
                }
                catch ( ... )
                {
                    // Remove the dead object from lookup and from lifetime operations.
                    page->slots[ slot_idx ].offset = INVALID_OFFSET;
                    for ( size_t offset = 0; offset != INVALID_OFFSET; )
                    {
                        auto* oh = reinterpret_cast< ObjectHeader* > ( m_buffer + offset );
                        if ( oh->object_offset == existing_offset )
                        {
                            oh->ops = nullptr;
                            break;
                        }
                        offset = oh->next_oh_offset;
                    }
                    throw;
                }
            }

            const size_t cursor = h->buffer_size;
            const size_t oh_align = alignof ( ObjectHeader );
            const size_t oh_padding = ( oh_align - ( cursor % oh_align ) ) % oh_align;
            const size_t oh_offset = cursor + oh_padding;

            const size_t t_align = alignof ( T );
            const size_t t_padding = ( t_align - ( ( oh_offset + sizeof ( ObjectHeader ) ) % t_align ) ) % t_align;
            const size_t t_offset = oh_offset + sizeof ( ObjectHeader ) + t_padding;

            const size_t required_bytes = t_offset + sizeof ( T );
            if ( required_bytes > h->buffer_capacity ) [[unlikely]]
            {
                grow_buffer ( required_bytes );
                h = get_header ();
                page = reinterpret_cast< Page* > ( h->page_table[ page_idx ] );
            }

            T* obj = construct_at ( m_buffer + t_offset, std::forward< Args > ( args )... );
            if constexpr ( !std::is_trivially_copyable_v< T > )
            {
                h->all_trivially_relocatable = false;
            }

            auto* oh = ::new ( static_cast< void* > ( m_buffer + oh_offset ) ) ObjectHeader ();
            oh->object_offset = t_offset;
            oh->next_oh_offset = INVALID_OFFSET;
            oh->ops = &TypeDispatcher< T, &unique_marker< T > >::ops;

            if ( h->last_oh_offset != INVALID_OFFSET )
            {
                auto* last_oh = reinterpret_cast< ObjectHeader* > ( m_buffer + h->last_oh_offset );
                last_oh->next_oh_offset = oh_offset;
            }
            h->last_oh_offset = oh_offset;

            page->slots[ slot_idx ].offset = t_offset;
            h->buffer_size = required_bytes;

            return *obj;
        }

        template < typename T >
        [[nodiscard]] inline T* get () noexcept
        {
            if ( !m_buffer )
                return nullptr;
            const FlexHeader* h = get_header ();

            const uint32_t type_id = TypeRegistry::get_id< T > ();
            const size_t page_idx = type_id >> Shift;
            const size_t slot_idx = type_id & Mask;

            if ( page_idx >= h->page_table_cap )
                return nullptr;
            if ( !h->page_table[ page_idx ] )
                return nullptr;

            auto* page = reinterpret_cast< Page* > ( h->page_table[ page_idx ] );
            const size_t offset = page->slots[ slot_idx ].offset;
            if ( offset == INVALID_OFFSET )
                return nullptr;

            return reinterpret_cast< T* > ( m_buffer + offset );
        }
        template < typename T, typename... Args >
        T& get_or_set ( Args&&... args )
        {
            // 1. 如果已存在，直接返回已有对象，绝不触发旧对象析构！
            if ( auto* existing = get< T > () )
            {
                return *existing;
            }
            // 2. 不存在时，才调用 set 原位初始化
            return set< T > ( std::forward< Args > ( args )... );
        }

        template < typename T >
        [[nodiscard]] inline const T* get () const noexcept
        {
            return const_cast< FlexVector* > ( this )->get< T > ();
        }

        template < typename T >
        [[nodiscard]] inline bool has () const noexcept
        {
            return get< T > () != nullptr;
        }

        // =====================================================================
        // 🚀 动态缓冲组件接口 (百万/亿级元素直接连续吐纳)
        // =====================================================================
        template < typename T >
        DynamicBuffer< T >& buffer ()
        {
            auto* buf = get< DynamicBuffer< T > > ();
            if ( !buf ) [[unlikely]]
            {
                buf = &set< DynamicBuffer< T > > ( m_resource );
            }
            return *buf;
        }

        template < typename T, typename... Args >
        inline T& append ( Args&&... args )
        {
            return buffer< T > ().emplace_back ( std::forward< Args > ( args )... );
        }

        template < typename T >
        [[nodiscard]] inline std::span< T > get_buffer () noexcept
        {
            auto* buf = get< DynamicBuffer< T > > ();
            return buf ? buf->span () : std::span< T >{};
        }

        template < typename T >
        [[nodiscard]] inline std::span< const T > get_buffer () const noexcept
        {
            const auto* buf = get< DynamicBuffer< T > > ();
            return buf ? buf->span () : std::span< const T >{};
        }

        template < typename T >
        [[nodiscard]] inline bool has_buffer () const noexcept
        {
            const auto* buf = get< DynamicBuffer< T > > ();
            return buf != nullptr && !buf->empty ();
        }

        template < typename T >
        [[nodiscard]] inline size_t buffer_size () const noexcept
        {
            const auto* buf = get< DynamicBuffer< T > > ();
            return buf ? buf->size () : 0;
        }

        // =====================================================================
        // 全局重置与状态查询
        // =====================================================================
        void clear () noexcept
        {
            if ( !m_buffer )
                return;
            FlexHeader* h = get_header ();
            if ( h->buffer_size == 0 )
                return;

            size_t curr_oh = 0;
            while ( curr_oh != INVALID_OFFSET )
            {
                auto* oh = reinterpret_cast< ObjectHeader* > ( m_buffer + curr_oh );
                size_t next = oh->next_oh_offset;
                if ( oh->ops != nullptr )
                    oh->ops->deleter ( m_buffer + oh->object_offset );
                curr_oh = next;
            }

            for ( size_t i = 0; i < h->page_table_cap; ++i )
            {
                if ( h->page_table[ i ] )
                {
                    auto* page = reinterpret_cast< Page* > ( h->page_table[ i ] );
                    std::memset ( static_cast< void* > ( page->slots ), 0xFF, sizeof ( page->slots ) );
                }
            }

            h->buffer_size = 0;
            h->last_oh_offset = INVALID_OFFSET;
            h->all_trivially_relocatable = true;
        }

        [[nodiscard]] size_t buffer_bytes () const noexcept
        {
            if ( !m_buffer )
                return 0;
            return get_header ()->buffer_size;
        }

        [[nodiscard]] bool empty () const noexcept
        {
            return buffer_bytes () == 0;
        }
        [[nodiscard]] std::pmr::memory_resource* get_allocator () const noexcept
        {
            return m_resource;
        }
    };

    static_assert ( sizeof ( FlexVector<> ) == 16, "FlexVector must occupy exactly 16 bytes!" );
}   // namespace StuCanvas::utils
